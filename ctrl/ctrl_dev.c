#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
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
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/ioctl.h>

#define CTRL_DEV_NAME       "ctrl_dev"
#define CTRL_CLASS_NAME     "ctrl_class"
#define CTRL_DEV_MAJOR      230

#define GPIO_BASE           512
#define GPIO_SOL_LED        (GPIO_BASE + 17)
#define GPIO_IR_SENSOR      (GPIO_BASE + 27)
#define GPIO_DHT11          (GPIO_BASE + 4)
#define GPIO_BTN_SOL        (GPIO_BASE + 22)
#define GPIO_BTN_RST        (GPIO_BASE + 23)

#define CTRL_IOC_MAGIC      'R'
#define CTRL_IOC_SET_SOL    _IOW(CTRL_IOC_MAGIC, 1, int)
#define CTRL_IOC_GET_IR     _IOR(CTRL_IOC_MAGIC, 2, unsigned int)
#define CTRL_IOC_RST_IR     _IO(CTRL_IOC_MAGIC, 3)
#define CTRL_IOC_READ_DHT   _IOR(CTRL_IOC_MAGIC, 4, struct dht11_data)
#define CTRL_IOC_GET_STATE  _IOR(CTRL_IOC_MAGIC, 5, struct ctrl_state)

struct dht11_data {
    int temp_c;
    int humi_pct;
    int valid;
};

struct ctrl_state {
    int sol_state;
    unsigned int ir_count;
    unsigned int btn_sol_presses;
    unsigned int btn_rst_presses;
};

static struct class *ctrl_class;
static struct device *ctrl_device;

static int ir_irq = -1;
static int btn_sol_irq = -1;
static int btn_rst_irq = -1;

static int sol_state = 0;
static unsigned int ir_count = 0;
static unsigned int btn_sol_presses = 0;
static unsigned int btn_rst_presses = 0;
static int event_ready = 0;

static unsigned long last_ir_j = 0;
static unsigned long last_btn_sol_j = 0;
static unsigned long last_btn_rst_j = 0;

static DEFINE_SPINLOCK(ctrl_lock);
static DEFINE_MUTEX(dht_mutex);
static DECLARE_WAIT_QUEUE_HEAD(ctrl_waitq);

static int configure_input_pull(unsigned int gpio, enum pin_config_param pull)
{
    struct gpio_desc *desc = gpio_to_desc(gpio);
    int ret;

    if (!desc) {
        pr_err("%s: gpio_to_desc failed for GPIO %u\n", CTRL_DEV_NAME, gpio);
        return -EINVAL;
    }

    ret = gpiod_direction_input(desc);
    if (ret) {
        pr_err("%s: gpiod_direction_input failed for GPIO %u (%d)\n",
               CTRL_DEV_NAME, gpio, ret);
        return ret;
    }

    ret = gpiod_set_config(desc, pinconf_to_config_packed(pull, 1));
    if (ret) {
        pr_warn("%s: gpiod_set_config(%d) failed for GPIO %u (%d)\n",
                CTRL_DEV_NAME, pull, gpio, ret);
    }

    return 0;
}

static irqreturn_t ir_isr(int irq, void *data)
{
    unsigned long now = jiffies;
    unsigned long flags;
    bool wake = false;

    spin_lock_irqsave(&ctrl_lock, flags);
    if (time_after(now, last_ir_j + msecs_to_jiffies(150))) {
        ir_count++;
        last_ir_j = now;
        WRITE_ONCE(event_ready, 1);
        wake = true;
    }
    spin_unlock_irqrestore(&ctrl_lock, flags);

    if (wake)
        wake_up_interruptible(&ctrl_waitq);

    return IRQ_HANDLED;
}

/* 버튼 1: 솔레노이드 상태 토글 */
static irqreturn_t btn_sol_isr(int irq, void *data)
{
    unsigned long now = jiffies;
    unsigned long flags;
    bool wake = false;

    if (gpio_get_value(GPIO_BTN_SOL) != 0)
        return IRQ_HANDLED;

    spin_lock_irqsave(&ctrl_lock, flags);
    if (time_after(now, last_btn_sol_j + msecs_to_jiffies(200))) {
        sol_state = sol_state ? 0 : 1;
        gpio_set_value(GPIO_SOL_LED, sol_state);
        btn_sol_presses++;
        last_btn_sol_j = now;
        WRITE_ONCE(event_ready, 1);
        wake = true;
    }
    spin_unlock_irqrestore(&ctrl_lock, flags);

    if (wake)
        wake_up_interruptible(&ctrl_waitq);

    return IRQ_HANDLED;
}

/* 버튼 2: IR 카운트 리셋 */
static irqreturn_t btn_rst_isr(int irq, void *data)
{
    unsigned long now = jiffies;
    unsigned long flags;
    bool wake = false;

    if (gpio_get_value(GPIO_BTN_RST) != 0)
        return IRQ_HANDLED;

    spin_lock_irqsave(&ctrl_lock, flags);
    if (time_after(now, last_btn_rst_j + msecs_to_jiffies(200))) {
        ir_count = 0;
        btn_rst_presses++;
        last_btn_rst_j = now;
        WRITE_ONCE(event_ready, 1);
        wake = true;
    }
    spin_unlock_irqrestore(&ctrl_lock, flags);

    if (wake)
        wake_up_interruptible(&ctrl_waitq);

    return IRQ_HANDLED;
}

static int read_dht11(struct dht11_data *out)
{
    uint8_t buf[5] = {0};
    unsigned long flags;
    int i, j, t;

    out->temp_c = 0;
    out->humi_pct = 0;
    out->valid = 0;

    if (gpio_direction_output(GPIO_DHT11, 0) < 0)
        return -EIO;
    msleep(20);
    if (gpio_direction_input(GPIO_DHT11) < 0)
        return -EIO;

    local_irq_save(flags);
    udelay(30);

    t = 0;
    while (gpio_get_value(GPIO_DHT11) == 1) {
        if (++t > 100) { local_irq_restore(flags); return -ETIMEDOUT; }
        udelay(1);
    }
    t = 0;
    while (gpio_get_value(GPIO_DHT11) == 0) {
        if (++t > 100) { local_irq_restore(flags); return -ETIMEDOUT; }
        udelay(1);
    }
    t = 0;
    while (gpio_get_value(GPIO_DHT11) == 1) {
        if (++t > 100) { local_irq_restore(flags); return -ETIMEDOUT; }
        udelay(1);
    }

    for (i = 0; i < 5; i++) {
        for (j = 0; j < 8; j++) {
            t = 0;
            while (gpio_get_value(GPIO_DHT11) == 0) {
                if (++t > 100) { local_irq_restore(flags); return -ETIMEDOUT; }
                udelay(1);
            }
            t = 0;
            while (gpio_get_value(GPIO_DHT11) == 1) {
                if (++t > 120) { local_irq_restore(flags); return -ETIMEDOUT; }
                udelay(1);
            }
            buf[i] <<= 1;
            if (t > 35)
                buf[i] |= 1;
        }
    }
    local_irq_restore(flags);

    if (((buf[0] + buf[1] + buf[2] + buf[3]) & 0xFF) != buf[4])
        return -EIO;

    out->humi_pct = buf[0];
    out->temp_c   = buf[2];
    out->valid    = 1;
    return 0;
}

static void gpio_ctrl_free(void)
{
    gpio_set_value(GPIO_SOL_LED, 0);
    if (btn_rst_irq >= 0) {
        free_irq(btn_rst_irq, NULL);
        btn_rst_irq = -1;
    }
    if (btn_sol_irq >= 0) {
        free_irq(btn_sol_irq, NULL);
        btn_sol_irq = -1;
    }
    if (ir_irq >= 0) {
        free_irq(ir_irq, NULL);
        ir_irq = -1;
    }

    gpio_free(GPIO_BTN_RST);
    gpio_free(GPIO_BTN_SOL);
    gpio_free(GPIO_DHT11);
    gpio_free(GPIO_IR_SENSOR);
    gpio_free(GPIO_SOL_LED);
}

static int gpio_ctrl_init(void)
{
    int ret;

    ret = gpio_request(GPIO_SOL_LED, "sol_led");
    if (ret < 0)
        return ret;
    ret = gpio_direction_output(GPIO_SOL_LED, 0);
    if (ret < 0)
        goto err_sol;

    ret = gpio_request(GPIO_IR_SENSOR, "ir_sensor");
    if (ret < 0)
        goto err_sol;
    ret = configure_input_pull(GPIO_IR_SENSOR, PIN_CONFIG_BIAS_PULL_UP);
    if (ret < 0)
        goto err_ir;

    ret = gpio_request(GPIO_DHT11, "dht11");
    if (ret < 0)
        goto err_ir;
    ret = gpio_direction_input(GPIO_DHT11);
    if (ret < 0)
        goto err_dht;

    ret = gpio_request(GPIO_BTN_SOL, "btn_sol");
    if (ret < 0)
        goto err_dht;
    ret = configure_input_pull(GPIO_BTN_SOL, PIN_CONFIG_BIAS_PULL_UP);
    if (ret < 0)
        goto err_btn_sol;

    ret = gpio_request(GPIO_BTN_RST, "btn_rst");
    if (ret < 0)
        goto err_btn_sol;
    ret = configure_input_pull(GPIO_BTN_RST, PIN_CONFIG_BIAS_PULL_UP);
    if (ret < 0)
        goto err_btn_rst;

    ir_irq = gpio_to_irq(GPIO_IR_SENSOR);
    if (ir_irq < 0) {
        ret = ir_irq;
        goto err_btn_rst;
    }
    ret = request_irq(ir_irq, ir_isr, IRQF_TRIGGER_FALLING, "ctrl_ir_irq", NULL);
    if (ret < 0) {
        ir_irq = -1;
        goto err_btn_rst;
    }

    btn_sol_irq = gpio_to_irq(GPIO_BTN_SOL);
    if (btn_sol_irq < 0) {
        ret = btn_sol_irq;
        goto err_ir_irq;
    }
    ret = request_irq(btn_sol_irq, btn_sol_isr, IRQF_TRIGGER_FALLING, "ctrl_btn_sol_irq", NULL);
    if (ret < 0) {
        btn_sol_irq = -1;
        goto err_ir_irq;
    }

    btn_rst_irq = gpio_to_irq(GPIO_BTN_RST);
    if (btn_rst_irq < 0) {
        ret = btn_rst_irq;
        goto err_btn_sol_irq;
    }
    ret = request_irq(btn_rst_irq, btn_rst_isr, IRQF_TRIGGER_FALLING, "ctrl_btn_rst_irq", NULL);
    if (ret < 0) {
        btn_rst_irq = -1;
        goto err_btn_sol_irq;
    }

    return 0;

err_btn_sol_irq:
    free_irq(btn_sol_irq, NULL);
    btn_sol_irq = -1;
err_ir_irq:
    free_irq(ir_irq, NULL);
    ir_irq = -1;
err_btn_rst:
    gpio_free(GPIO_BTN_RST);
err_btn_sol:
    gpio_free(GPIO_BTN_SOL);
err_dht:
    gpio_free(GPIO_DHT11);
err_ir:
    gpio_free(GPIO_IR_SENSOR);
err_sol:
    gpio_set_value(GPIO_SOL_LED, 0);
    gpio_free(GPIO_SOL_LED);
    return ret;
}

static int ctrl_open(struct inode *inode, struct file *filp)
{
    return 0;
}

static int ctrl_release(struct inode *inode, struct file *filp)
{
    return 0;
}

static ssize_t ctrl_read(struct file *filp, char __user *buf, size_t count, loff_t *f_pos)
{
    struct ctrl_state st;
    unsigned long flags;

    if (count < sizeof(st))
        return -EINVAL;

    if (!(filp->f_flags & O_NONBLOCK)) {
        if (wait_event_interruptible(ctrl_waitq, READ_ONCE(event_ready) != 0))
            return -ERESTARTSYS;
    }

    spin_lock_irqsave(&ctrl_lock, flags);
    st.sol_state       = sol_state;
    st.ir_count        = ir_count;
    st.btn_sol_presses = btn_sol_presses;
    st.btn_rst_presses = btn_rst_presses;
    WRITE_ONCE(event_ready, 0);
    spin_unlock_irqrestore(&ctrl_lock, flags);

    if (copy_to_user(buf, &st, sizeof(st)))
        return -EFAULT;

    return sizeof(st);
}

static long ctrl_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    int val;
    unsigned int cnt;
    struct dht11_data dht;
    struct ctrl_state st;
    unsigned long flags;
    int ret;

    switch (cmd) {
    case CTRL_IOC_SET_SOL:
        if (copy_from_user(&val, (int __user *)arg, sizeof(val)))
            return -EFAULT;
        spin_lock_irqsave(&ctrl_lock, flags);
        sol_state = val ? 1 : 0;
        gpio_set_value(GPIO_SOL_LED, sol_state);
        spin_unlock_irqrestore(&ctrl_lock, flags);
        return 0;

    case CTRL_IOC_GET_IR:
        spin_lock_irqsave(&ctrl_lock, flags);
        cnt = ir_count;
        spin_unlock_irqrestore(&ctrl_lock, flags);
        if (copy_to_user((unsigned int __user *)arg, &cnt, sizeof(cnt)))
            return -EFAULT;
        return 0;

    case CTRL_IOC_RST_IR:
        spin_lock_irqsave(&ctrl_lock, flags);
        ir_count = 0;
        spin_unlock_irqrestore(&ctrl_lock, flags);
        return 0;

    case CTRL_IOC_READ_DHT:
        mutex_lock(&dht_mutex);
        ret = read_dht11(&dht);
        mutex_unlock(&dht_mutex);
        if (copy_to_user((struct dht11_data __user *)arg, &dht, sizeof(dht)))
            return -EFAULT;
        return ret;

    case CTRL_IOC_GET_STATE:
        spin_lock_irqsave(&ctrl_lock, flags);
        st.sol_state       = sol_state;
        st.ir_count        = ir_count;
        st.btn_sol_presses = btn_sol_presses;
        st.btn_rst_presses = btn_rst_presses;
        spin_unlock_irqrestore(&ctrl_lock, flags);
        if (copy_to_user((struct ctrl_state __user *)arg, &st, sizeof(st)))
            return -EFAULT;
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
    unsigned long init_j = jiffies - msecs_to_jiffies(500);

    last_ir_j = init_j;
    last_btn_sol_j = init_j;
    last_btn_rst_j = init_j;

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

    pr_info("%s: loaded (major %d, Active-Low pull-up on GPIO %d, %d)\n",
            CTRL_DEV_NAME, CTRL_DEV_MAJOR, GPIO_BTN_SOL, GPIO_BTN_RST);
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
    pr_info("%s: unloaded\n", CTRL_DEV_NAME);
}

module_init(ctrl_init);
module_exit(ctrl_exit);

MODULE_AUTHOR("Bushdoor");
MODULE_DESCRIPTION("RPi4 Ctrl Driver");
MODULE_LICENSE("Dual BSD/GPL");
