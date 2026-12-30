#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/version.h>
#include <linux/fs.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/fcntl.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/jiffies.h>

#include "ctrl_ioctl.h"

#define CTRL_CLASS_NAME     "ctrl_class"

#define GPIO_BASE           512
#define GPIO_FIRE_LED       (GPIO_BASE + 17)    /* BCM17: STM32 실제 솔레노이드 상태 표시 LED */
#define GPIO_BTN_FIRE       (GPIO_BASE + 22)    /* BCM22: 솔레노이드 발사 버튼 (Active-Low) */
#define GPIO_BTN_MODE       (GPIO_BASE + 23)    /* BCM23: 발사 모드 변경 버튼 (Active-Low) */

#define BTN_DEBOUNCE_MS     30

static struct class *ctrl_class;
static struct device *ctrl_device;

static int btn_fire_irq = -1;
static int btn_mode_irq = -1;

static struct timer_list btn_fire_timer;
static struct timer_list btn_mode_timer;

static int fire_pressed = 0;
static int mode_btn_pressed = 0;
static int fire_mode = CTRL_FIRE_MODE_SINGLE;
static int led_on = 0;
static unsigned int fire_press_count = 0;
static unsigned int mode_press_count = 0;
static int event_ready = 0;

static DEFINE_SPINLOCK(ctrl_lock);
static DECLARE_WAIT_QUEUE_HEAD(ctrl_waitq);

static void delete_timer_safe(struct timer_list *t)
{
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 2, 0)
    timer_delete_sync(t);
#else
    del_timer_sync(t);
#endif
}

static int configure_input_pull(unsigned int gpio, enum pin_config_param pull)
{
    struct gpio_desc *desc = gpio_to_desc(gpio);
    int ret;

    if (!desc)
        return -EINVAL;

    ret = gpiod_direction_input(desc);
    if (ret)
        return ret;

    (void)gpiod_set_config(desc, pinconf_to_config_packed(pull, 1));

    return 0;
}

/* BCM22 디바운스 콜백: 발사 트리거 눌림/뗌 상태 반영 */
static void btn_fire_debounce_cb(struct timer_list *t)
{
    unsigned long flags;
    int pressed = (gpio_get_value(GPIO_BTN_FIRE) == 0) ? 1 : 0;
    bool wake = false;

    (void)t;

    spin_lock_irqsave(&ctrl_lock, flags);
    if (pressed != fire_pressed) {
        fire_pressed = pressed;
        if (pressed)
            fire_press_count++;
        WRITE_ONCE(event_ready, 1);
        wake = true;
    }
    spin_unlock_irqrestore(&ctrl_lock, flags);

    if (wake)
        wake_up_interruptible(&ctrl_waitq);
}

/* BCM23 디바운스 콜백: 단발(0) -> 점사(1) -> 연사(2) 순환 */
static void btn_mode_debounce_cb(struct timer_list *t)
{
    unsigned long flags;
    int pressed = (gpio_get_value(GPIO_BTN_MODE) == 0) ? 1 : 0;
    bool wake = false;

    (void)t;

    spin_lock_irqsave(&ctrl_lock, flags);
    if (pressed != mode_btn_pressed) {
        mode_btn_pressed = pressed;
        if (pressed) {
            fire_mode = (fire_mode + 1) % CTRL_FIRE_MODE_COUNT;
            mode_press_count++;
            WRITE_ONCE(event_ready, 1);
            wake = true;
        }
    }
    spin_unlock_irqrestore(&ctrl_lock, flags);

    if (wake)
        wake_up_interruptible(&ctrl_waitq);
}

static irqreturn_t btn_fire_isr(int irq, void *data)
{
    (void)irq;
    (void)data;
    mod_timer(&btn_fire_timer, jiffies + msecs_to_jiffies(BTN_DEBOUNCE_MS));
    return IRQ_HANDLED;
}

static irqreturn_t btn_mode_isr(int irq, void *data)
{
    (void)irq;
    (void)data;
    mod_timer(&btn_mode_timer, jiffies + msecs_to_jiffies(BTN_DEBOUNCE_MS));
    return IRQ_HANDLED;
}

static void gpio_ctrl_free(void)
{
    if (btn_mode_irq >= 0) {
        free_irq(btn_mode_irq, NULL);
        btn_mode_irq = -1;
    }
    if (btn_fire_irq >= 0) {
        free_irq(btn_fire_irq, NULL);
        btn_fire_irq = -1;
    }

    delete_timer_safe(&btn_mode_timer);
    delete_timer_safe(&btn_fire_timer);

    led_on = 0;
    gpio_set_value(GPIO_FIRE_LED, 0);
    gpio_free(GPIO_BTN_MODE);
    gpio_free(GPIO_BTN_FIRE);
    gpio_free(GPIO_FIRE_LED);
}

static int gpio_ctrl_init(void)
{
    int ret;

    timer_setup(&btn_fire_timer, btn_fire_debounce_cb, 0);
    timer_setup(&btn_mode_timer, btn_mode_debounce_cb, 0);

    ret = gpio_request(GPIO_FIRE_LED, "fire_led");
    if (ret < 0)
        return ret;
    ret = gpio_direction_output(GPIO_FIRE_LED, 0);
    if (ret < 0)
        goto err_led;

    ret = gpio_request(GPIO_BTN_FIRE, "btn_fire");
    if (ret < 0)
        goto err_led;
    ret = configure_input_pull(GPIO_BTN_FIRE, PIN_CONFIG_BIAS_PULL_UP);
    if (ret < 0)
        goto err_btn_fire;

    ret = gpio_request(GPIO_BTN_MODE, "btn_mode");
    if (ret < 0)
        goto err_btn_fire;
    ret = configure_input_pull(GPIO_BTN_MODE, PIN_CONFIG_BIAS_PULL_UP);
    if (ret < 0)
        goto err_btn_mode;

    fire_pressed = (gpio_get_value(GPIO_BTN_FIRE) == 0) ? 1 : 0;
    mode_btn_pressed = (gpio_get_value(GPIO_BTN_MODE) == 0) ? 1 : 0;

    btn_fire_irq = gpio_to_irq(GPIO_BTN_FIRE);
    if (btn_fire_irq < 0) {
        ret = btn_fire_irq;
        goto err_btn_mode;
    }
    ret = request_irq(btn_fire_irq, btn_fire_isr,
                      IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING,
                      "ctrl_btn_fire_irq", NULL);
    if (ret < 0) {
        btn_fire_irq = -1;
        goto err_btn_mode;
    }

    btn_mode_irq = gpio_to_irq(GPIO_BTN_MODE);
    if (btn_mode_irq < 0) {
        ret = btn_mode_irq;
        goto err_btn_fire_irq;
    }
    ret = request_irq(btn_mode_irq, btn_mode_isr,
                      IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING,
                      "ctrl_btn_mode_irq", NULL);
    if (ret < 0) {
        btn_mode_irq = -1;
        goto err_btn_fire_irq;
    }

    return 0;

err_btn_fire_irq:
    free_irq(btn_fire_irq, NULL);
    btn_fire_irq = -1;
    delete_timer_safe(&btn_fire_timer);
err_btn_mode:
    gpio_free(GPIO_BTN_MODE);
err_btn_fire:
    gpio_free(GPIO_BTN_FIRE);
err_led:
    gpio_set_value(GPIO_FIRE_LED, 0);
    gpio_free(GPIO_FIRE_LED);
    return ret;
}

static int ctrl_open(struct inode *inode, struct file *filp)
{
    (void)inode;
    (void)filp;
    return 0;
}

static int ctrl_release(struct inode *inode, struct file *filp)
{
    (void)inode;
    (void)filp;
    return 0;
}

static ssize_t ctrl_read(struct file *filp, char __user *buf, size_t count, loff_t *f_pos)
{
    struct ctrl_state st;
    unsigned long flags;

    (void)f_pos;

    if (count < sizeof(st))
        return -EINVAL;

    if (!(filp->f_flags & O_NONBLOCK)) {
        if (wait_event_interruptible(ctrl_waitq, READ_ONCE(event_ready) != 0))
            return -ERESTARTSYS;
    }

    spin_lock_irqsave(&ctrl_lock, flags);
    st.fire_pressed     = fire_pressed;
    st.fire_mode        = fire_mode;
    st.led_on           = led_on;
    st.fire_press_count = fire_press_count;
    st.mode_press_count = mode_press_count;
    WRITE_ONCE(event_ready, 0);
    spin_unlock_irqrestore(&ctrl_lock, flags);

    if (copy_to_user(buf, &st, sizeof(st)))
        return -EFAULT;

    return sizeof(st);
}

static long ctrl_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct ctrl_state st;
    unsigned long flags;
    int val;
    bool wake = false;

    (void)filp;

    switch (cmd) {
    case CTRL_IOC_GET_STATE:
        spin_lock_irqsave(&ctrl_lock, flags);
        st.fire_pressed     = fire_pressed;
        st.fire_mode        = fire_mode;
        st.led_on           = led_on;
        st.fire_press_count = fire_press_count;
        st.mode_press_count = mode_press_count;
        spin_unlock_irqrestore(&ctrl_lock, flags);
        if (copy_to_user((struct ctrl_state __user *)arg, &st, sizeof(st)))
            return -EFAULT;
        return 0;

    case CTRL_IOC_SET_FIRE_MODE:
        if (copy_from_user(&val, (int __user *)arg, sizeof(val)))
            return -EFAULT;
        if (val < 0 || val >= CTRL_FIRE_MODE_COUNT)
            return -EINVAL;
        spin_lock_irqsave(&ctrl_lock, flags);
        if (fire_mode != val) {
            fire_mode = val;
            WRITE_ONCE(event_ready, 1);
            wake = true;
        }
        spin_unlock_irqrestore(&ctrl_lock, flags);
        if (wake)
            wake_up_interruptible(&ctrl_waitq);
        return 0;

    case CTRL_IOC_SET_LED:
        if (copy_from_user(&val, (int __user *)arg, sizeof(val)))
            return -EFAULT;
        spin_lock_irqsave(&ctrl_lock, flags);
        led_on = val ? 1 : 0;
        gpio_set_value(GPIO_FIRE_LED, led_on);
        spin_unlock_irqrestore(&ctrl_lock, flags);
        return 0;

    default:
        return -ENOTTY;
    }
}

static __poll_t ctrl_poll(struct file *filp, struct poll_table_struct *wait)
{
    __poll_t mask = 0;
    unsigned long flags;

    poll_wait(filp, &ctrl_waitq, wait);

    spin_lock_irqsave(&ctrl_lock, flags);
    if (READ_ONCE(event_ready))
        mask |= EPOLLIN | EPOLLRDNORM;
    spin_unlock_irqrestore(&ctrl_lock, flags);

    return mask;
}

static const struct file_operations ctrl_fops = {
    .owner          = THIS_MODULE,
    .open           = ctrl_open,
    .release        = ctrl_release,
    .read           = ctrl_read,
    .unlocked_ioctl = ctrl_ioctl,
    .poll           = ctrl_poll,
};

static int __init ctrl_init(void)
{
    int ret;

    ret = gpio_ctrl_init();
    if (ret < 0)
        return ret;

    ret = register_chrdev(CTRL_DEV_MAJOR, CTRL_DEV_NAME, &ctrl_fops);
    if (ret < 0)
        goto err_chrdev;

    ctrl_class = class_create(CTRL_CLASS_NAME);
    if (IS_ERR(ctrl_class)) {
        ret = PTR_ERR(ctrl_class);
        goto err_class;
    }

    ctrl_device = device_create(ctrl_class, NULL, MKDEV(CTRL_DEV_MAJOR, 0), NULL, CTRL_DEV_NAME);
    if (IS_ERR(ctrl_device)) {
        ret = PTR_ERR(ctrl_device);
        goto err_device;
    }

    return 0;

err_device:
    class_destroy(ctrl_class);
err_class:
    unregister_chrdev(CTRL_DEV_MAJOR, CTRL_DEV_NAME);
err_chrdev:
    gpio_ctrl_free();
    return ret;
}

static void __exit ctrl_exit(void)
{
    device_destroy(ctrl_class, MKDEV(CTRL_DEV_MAJOR, 0));
    class_destroy(ctrl_class);
    unregister_chrdev(CTRL_DEV_MAJOR, CTRL_DEV_NAME);
    gpio_ctrl_free();
}

module_init(ctrl_init);
module_exit(ctrl_exit);

MODULE_AUTHOR("Bushdoor");
MODULE_DESCRIPTION("RPi4 Solenoid Trigger, Mode Button & BCM17 LED Driver");
MODULE_LICENSE("Dual BSD/GPL");
