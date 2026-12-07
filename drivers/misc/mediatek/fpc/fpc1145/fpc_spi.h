#ifndef __FPC_SPI_H__
#define __FPC_SPI_H__

#define FPC1020_DEV_NAME                        "fpc"

#define FPC1020_SPI_CLOCK_SPEED                 (5 * 1000000U)

#define FPC1020_RESET_RETRIES			2
#define FPC1020_RESET_LOW_US			1000
#define FPC1020_RESET_HIGH1_US			100
#define FPC1020_RESET_HIGH2_US			1250

typedef struct {
	struct device          *device;
	struct cdev            cdev;
	dev_t                  devno;
	u32                    reset_gpio;
	u32                    irq_gpio;
} fpc_spi_data_t;



/* Linux 3.18 DT/GPIO compatibility shims for OPPO A1601 FPC1145 */
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#ifndef GPIO_MODE_00
#define GPIO_MODE_00 0
#define GPIO_MODE_01 1
#define GPIO_DIR_IN  0
#define GPIO_DIR_OUT 1
#define GPIO_PULL_DISABLE 0
#define GPIO_OUT_ZERO 0
#define GPIO_OUT_ONE  1
#define CUST_EINT_FPC_NUM 18
#define GPIO_FPC_EINT_PIN  fpc_a1601_get_gpio("irq-gpio")
#define GPIO_FPC_RESET_PIN fpc_a1601_get_gpio("rst-gpio")
#define GPIO_FPC_ID1_PIN   fpc_a1601_get_gpio("id1-gpio")
#define GPIO_FPC_ID2_PIN   fpc_a1601_get_gpio("id2-gpio")
#define GPIO_FPC_CS_PIN    0
#define GPIO_SPI_CS_PIN    0
#define GPIO_SPI_MOSI_PIN  0
#define GPIO_SPI_MISO_PIN  0
#define GPIO_SPI_SCK_PIN   0
static inline int fpc_a1601_get_gpio(const char *prop)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "mediatek, FPC-eint");
	int g = np ? of_get_named_gpio(np, prop, 0) : -1;
	return gpio_is_valid(g) ? g : -1;
}
static inline int mt_set_gpio_mode(int pin, int mode) { return 0; }
static inline int mt_set_gpio_dir(int pin, int dir)
{
	if (gpio_is_valid(pin)) {
		if (dir == GPIO_DIR_OUT)
			gpio_direction_output(pin, 1);
		else
			gpio_direction_input(pin);
	}
	return 0;
}
static inline int mt_set_gpio_pull_enable(int pin, int en) { return 0; }
static inline int mt_set_gpio_out(int pin, int val)
{
	if (gpio_is_valid(pin))
		gpio_set_value(pin, val);
	return 0;
}
static inline int mt_get_gpio_in(int pin)
{
	return gpio_is_valid(pin) ? gpio_get_value(pin) : 0;
}
#endif

#endif