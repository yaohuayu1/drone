

typedef struct 
{
    int32_t (*get_pin)(const char *name);
    void (*set_mode)(uint32_t pin, uint32_t mode);
    void (*write_pin)(uint32_t pin, uint8_t value);
    int32_t (*read_pin)(uint32_t pin);
    int32_t (*attach_irq)(int32_t pin, uint8_t mode, void (*hdr)(void *args), void *args);
    int32_t (*dettach_irq)(int32_t pin);
    int32_t(*irq_enable)(int32_t pin, uint8_t enable);
} drv_gpio_t;

extern drv_gpio_t *gpio;
