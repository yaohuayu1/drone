




/* 错误码：对齐 RT-Thread 的用法，方便旧代码迁移 */
#define GPIO_OK           0
#define GPIO_EINVAL      (-1)   /* 参数错误，对应 -RT_EINVAL   */
#define GPIO_EBUSY       (-2)   /* 已占用，对应 -RT_EBUSY      */
#define GPIO_ENOSYS      (-3)   /* 不支持，对应 -RT_ENOSYS     */

/* 模式 / 中断模式：值可以照抄 RT-Thread 的定义，方便旧代码不改 */
#define PIN_MODE_OUTPUT         0x00
#define PIN_MODE_INPUT          0x01
#define PIN_MODE_INPUT_PULLUP   0x02
#define PIN_MODE_INPUT_PULLDOWN 0x03
#define PIN_MODE_OUTPUT_OD      0x04

#define PIN_IRQ_MODE_RISING         0x00
#define PIN_IRQ_MODE_FALLING        0x01
#define PIN_IRQ_MODE_RISING_FALLING 0x02

#define PIN_IRQ_ENABLE   1
#define PIN_IRQ_DISABLE  0

#define PIN_LOW   0
#define PIN_HIGH  1

///* 用 int32_t 代替 rt_base_t */
typedef int32_t gpio_pin_t;

///* 对外的 pin 操作 API：去掉 rt_device_t，直接操作硬件 */
//int32_t gpio_pin_get(const char *name);            /* "PA.0" -> pin 编号 */
//void    gpio_pin_mode (gpio_pin_t pin, uint8_t mode);
//void    gpio_pin_write(gpio_pin_t pin, uint8_t value);
//int32_t gpio_pin_read (gpio_pin_t pin);

//int32_t gpio_pin_attach_irq(gpio_pin_t pin, uint8_t mode,
//                            void (*hdr)(void *args), void *args);
//int32_t gpio_pin_detach_irq(gpio_pin_t pin);
//int32_t gpio_pin_irq_enable(gpio_pin_t pin, uint8_t enabled);

//int gpio_driver_init(void);   /* 代替 rt_hw_pin_init() */

typedef struct 
{
    int32_t (*get_pin)(const char *name);
    void (*write_pin)(int32_t pin, uint8_t value);
    int32_t (*read_pin)(int32_t pin);
    void (*set_mode)(int32_t pin, uint8_t mode);
    int32_t (*attach_irq)(int32_t pin,uint8_t mode, void (*hdr)(void *args), void *args);
    int32_t (*dettach_irq)(int32_t pin);
    int32_t (*irq_enable)(int32_t pin,uint8_t enabled);
}drvp_gpio_t;




