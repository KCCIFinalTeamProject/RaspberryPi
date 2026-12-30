#ifndef CTRL_IOCTL_H
#define CTRL_IOCTL_H

#ifdef __KERNEL__
#include <linux/ioctl.h>
#else
#include <sys/ioctl.h>
#endif

#define CTRL_DEV_NAME           "ctrl_dev"
#define CTRL_DEV_MAJOR          230

/* Solenoid fire modes (BCM23 cycles: SINGLE -> BURST -> AUTO -> SINGLE) */
#define CTRL_FIRE_MODE_SINGLE   0   /* 단발 */
#define CTRL_FIRE_MODE_BURST    1   /* 점사 */
#define CTRL_FIRE_MODE_AUTO     2   /* 연사 */
#define CTRL_FIRE_MODE_COUNT    3

struct ctrl_state {
    int fire_pressed;               /* BCM22 현재 눌림 상태 (0: 뗌, 1: 눌림) */
    int fire_mode;                  /* 0: 단발, 1: 점사, 2: 연사 */
    int led_on;                     /* BCM17 LED 현재 출력 상태 (0: OFF, 1: ON) */
    unsigned int fire_press_count;  /* BCM22 눌림 누적 카운트 */
    unsigned int mode_press_count;  /* BCM23 모드 변경 눌림 누적 카운트 */
};

#define CTRL_IOC_MAGIC          'R'
#define CTRL_IOC_GET_STATE      _IOR(CTRL_IOC_MAGIC, 1, struct ctrl_state)
#define CTRL_IOC_SET_FIRE_MODE  _IOW(CTRL_IOC_MAGIC, 2, int)
#define CTRL_IOC_SET_LED        _IOW(CTRL_IOC_MAGIC, 3, int)

#endif /* CTRL_IOCTL_H */
