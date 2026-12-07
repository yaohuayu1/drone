#include "sys.h"
extern drvp_gpio_t* drvp_gpio;

/*-----------------------------------------------------------------------------------*/
static int32_t get_pin(const char* name)
{
    return drvp_gpio->get_pin(name);
}

/*-----------------------------------------------------------------------------------*/
static void set_mode(uint32_t pin,uint32_t mode)
{
    drvp_gpio->set_mode(pin,mode);
}
/*-----------------------------------------------------------------------------------*/
static void write_pin(uint32_t pin,uint8_t value)
{
    drvp_gpio->write_pin(pin,value);
}
/*-----------------------------------------------------------------------------------*/
static int32_t read_pin(uint32_t pin)
{
    return drvp_gpio->read_pin(pin);
}

/*-----------------------------------------------------------------------------------*/
static int32_t attach_irq(int32_t pin,uint8_t mode, void (*hdr)(void *args), void *args)
{
    return drvp_gpio->attach_irq(pin,mode,hdr,args);
}
/*-----------------------------------------------------------------------------------*/

static int32_t dettach_irq(int32_t pin)
{
    return drvp_gpio->dettach_irq(pin);
}
/*-----------------------------------------------------------------------------------*/
static int32_t irq_enable(int32_t pin,uint8_t enable)
{
    return drvp_gpio->irq_enable(pin,enable);
}
/*-----------------------------------------------------------------------------------*/
static drv_gpio_t do_drv_gpio =
{
        .get_pin = get_pin,
        .set_mode = set_mode,
        .write_pin = write_pin,
        .read_pin = read_pin,
        .attach_irq = attach_irq,
        .dettach_irq = dettach_irq,
        .irq_enable = irq_enable,
};

drv_gpio_t *gpio = &do_drv_gpio;
