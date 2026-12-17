/* Goodix's fingerprint sensor linux driver for TEE
 *
 * 2010 - 2015 Goodix Technology.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include "gf_spi_tee.h"
#include "gf_platform.h"
#include <linux/notifier.h>
#include "../../../../drivers/gpu/drm/mediatek/mediatek_v2/mtk_disp_notify.h"
#include "../../../../drivers/gpu/drm/mediatek/mediatek_v2/mtk_panel_ext.h"

/* align=2, 2 bytes align */
/* align=4, 4 bytes align */
/* align=8, 8 bytes align */
#define ROUND_UP(x, align)      ((x+(align-1))&~(align-1))

static struct spi_device *gf_spi_dev;

static int gf_drm_notifier_callback(struct notifier_block *self, unsigned long event, void *data);

static unsigned int bufsiz = (25 * 1024);
module_param(bufsiz, uint, S_IRUGO);
MODULE_PARM_DESC(bufsiz, "maximum data bytes for SPI message");

extern void mt_spi_enable_master_clk(struct spi_device *spidev);
extern void mt_spi_disable_master_clk(struct spi_device *spidev);
extern void gf_netlink_send(struct gf_device *gf_dev, const int command);

static int gf_spi_probe(struct spi_device *spi);
static int gf_spi_remove(struct spi_device *spi);
#ifdef GF_POWER_GPIO
static int gf_power_on_by_gpio(struct gf_device *gf_dev);
static int gf_power_off_by_gpio(struct gf_device *gf_dev);
#elif defined(GF_POWER_EXT_LDO)
static int gf_power_on_by_exldo(struct gf_device *gf_dev);
static int gf_power_off_by_exldo(struct gf_device *gf_dev);
#elif defined(GF_POWER_PMIC_LDO)
static int gf_power_on_by_ldo(struct gf_device *gf_dev);
static int gf_power_off_by_ldo(struct gf_device *gf_dev);
#endif


static const struct of_device_id gf_spi_of_match[] = {
    { .compatible = "goodix,spi-driver", },
    {},
};
MODULE_DEVICE_TABLE(of, gf_spi_of_match);

static struct spi_driver gf_spi_driver = {
    .driver = {
        .name = GF_DEV_NAME,
        .bus = &spi_bus_type,
        .owner = THIS_MODULE,
#if IS_ENABLED(CONFIG_OF)
        .of_match_table = gf_spi_of_match,
#endif
    },
    .probe = gf_spi_probe,
    .remove = gf_spi_remove,
};

#ifdef GF_READ_CHIP_ID
static int init_spi(struct spi_device *spi){
    smas->spi = spi;
    smas->spi->max_speed_hz = SPI_SPEED;
    spi_setup(spi);
    INIT_LIST_HEAD(&smas->dev_entry);
    return 0;
}

static int deinit_spi(struct spi_device *spi){
    smas->spi = NULL;
    return 0;
}
int sp_mode_read_chipid(void)
{
	uint8_t write_buffer[5] = {0, 0, 0, 0,0};
	uint8_t read_buffer[5] = {0, 0, 0, 0,0};
	uint8_t chipid = 0;
	
	write_buffer[0] = 0x70;	//read drv
    write_buffer[1] = 0;
    write_buffer[2] = 0;
    write_buffer[3] = 0;
    write_buffer[4] = 0;
#ifdef TEE_ID_COMPATIBLE_TRUSTKERNEL
    mas_tee_spi_transfer(write_buffer, read_buffer, 5);
#else
    mas_sync(write_buffer, read_buffer, 5);
#endif
	msleep(3);
	
	write_buffer[0] = 0x90;		//read drv
    write_buffer[1] = 0x08;
    write_buffer[2] = 0;
    write_buffer[3] = 0;
    write_buffer[4] = 0;
	
#ifdef TEE_ID_COMPATIBLE_TRUSTKERNEL
    mas_tee_spi_transfer(write_buffer, read_buffer, 5);
#else
    mas_sync(write_buffer, read_buffer, 5);
#endif
	chipid = read_buffer[3];
	printk("sp mode read chip id %d", chipid);
	
	return chipid;
}

int sp_mode_read_chipid_e026(void)
{
	uint8_t write_buffer[5] = {0, 0, 0, 0,0};
	uint8_t read_buffer[5] = {0, 0, 0, 0,0};
	uint8_t chipid = 0;
	
	write_buffer[0] = 0x90;		//read drv
    write_buffer[1] = 0x0b;
    write_buffer[2] = 0;
    write_buffer[3] = 0;
    write_buffer[4] = 0;
	
#ifdef TEE_ID_COMPATIBLE_TRUSTKERNEL
    mas_tee_spi_transfer(write_buffer, read_buffer, 5);
#else
    mas_sync(write_buffer, read_buffer, 5);
#endif
	chipid = read_buffer[3];
	printk("sp mode e026 read chip id %d", chipid);
	
	return chipid;
}
/*
 * init_connect function to check whether the chip is microarray's 
 * @return 0 not 1 yes
 * param void
 */
int init_connect(void){
    int i;
    int chipid = 0;
    MALOGD("start");
    for(i=0; i<4; i++){
    	stxb[0] = 0x8c;
    	stxb[1] = 0xff;
    	stxb[2] = 0xff;
    	stxb[3] = 0xff;
#ifdef TEE_ID_COMPATIBLE_TRUSTKERNEL
        mas_tee_spi_transfer(stxb, srxb, 4);
#else
    	mas_sync(stxb, srxb, 4);
#endif
    	msleep(8);
        stxb[0] = 0x00;
        stxb[1] = 0xff;
        stxb[2] = 0xff;
        stxb[3] = 0xff;
#ifdef TEE_ID_COMPATIBLE_TRUSTKERNEL
        ret = mas_tee_spi_transfer(stxb, srxb, 4);
#else
    	ret = mas_sync(stxb, srxb, 4);
#endif
        if(ret!=0) MALOGW("do init_connect failed!");
		printk("guq srxb[3] = %d srxb[2] = %d\n", srxb[3], srxb[2]);
        if(srxb[3] == 0x41 || srxb[3] == 0x45) return 1;
		chipid = sp_mode_read_chipid();
		if(chipid == 32 || chipid == 26) return 1;
		chipid = sp_mode_read_chipid_e026();
		if(chipid == 74) return 1;
    }
    MALOGD("end");
    return 0;   
}


int deinit_connect(void){
	mas_free_dts_info();
    return 0;   
}
#endif
static int gf_spi_probe(struct spi_device *spi)
{
    gf_spi_dev = spi;
#ifdef GF_READ_CHIP_ID
#endif
    gf_debug(INFO_LOG, "%s gf_spi_probe\n", __func__);
    return 0;
}

static int gf_spi_remove(struct spi_device *spi)
{
    gf_debug(INFO_LOG, "%s gf_spi_remove\n", __func__);
#ifdef GF_READ_CHIP_ID
#endif
    gf_spi_dev = NULL;
    return 0;
}

void gf_spi_clk_enable(struct gf_device *gf_dev)
{
    if (gf_spi_dev) {
        mt_spi_enable_master_clk(gf_spi_dev);
    } else {
        gf_debug(INFO_LOG, "gf_spi_clk_enable dev is null.\n");
    }
}

void gf_spi_clk_disable(struct gf_device *gf_dev)
{
    if (gf_spi_dev) {
        mt_spi_disable_master_clk(gf_spi_dev);
    } else {
        gf_debug(INFO_LOG, "gf_spi_clk_disable dev is null.\n");
    }
}

#if 1
static int gf_drm_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
    struct gf_device *gf_dev = container_of(self, struct gf_device, notifier);
    int blank = *((int *)data);

    gf_debug(INFO_LOG, "[%s] : enter, event = %lu, blank=0x%x\n", __func__, event, blank);

    if ((MTK_DISP_BLANK_UNBLANK == blank) && (MTK_DISP_EVENT_BLANK == event)) {
        gf_debug(INFO_LOG, "[%s] : lcd on notify\n", __func__);
        gf_netlink_send(gf_dev, GF_NETLINK_SCREEN_ON);
    } else if ((MTK_DISP_BLANK_POWERDOWN == blank) && (MTK_DISP_EARLY_EVENT_BLANK == event)) {
        gf_debug(INFO_LOG, "[%s] : lcd off notify\n", __func__);
        gf_netlink_send(gf_dev, GF_NETLINK_SCREEN_OFF);
    } else {
        gf_debug(INFO_LOG, "[%s] : other notifier, ignore\n", __func__);
    }

    return 0;
}

#else
static int gf_fb_notifier_callback(struct notifier_block *self,
            unsigned long event, void *data)
{
    struct gf_device *gf_dev = NULL;
    struct fb_event *evdata = data;
    unsigned int blank;
    int retval = 0;
    FUNC_ENTRY();

    /* If we aren't interested in this event, skip it immediately ... */
    if (event != FB_EVENT_BLANK /* FB_EARLY_EVENT_BLANK */)
        return 0;

    gf_dev = container_of(self, struct gf_device, notifier);
    blank = *(int *)evdata->data;

    gf_debug(INFO_LOG, "[%s] : enter, blank=0x%x\n", __func__, blank);

    switch (blank) {
    case FB_BLANK_UNBLANK:
        gf_debug(INFO_LOG, "[%s] : lcd on notify\n", __func__);
        gf_netlink_send(gf_dev, GF_NETLINK_SCREEN_ON);
        break;

    case FB_BLANK_POWERDOWN:
        gf_debug(INFO_LOG, "[%s] : lcd off notify\n", __func__);
        gf_netlink_send(gf_dev, GF_NETLINK_SCREEN_OFF);
        break;

    default:
        gf_debug(INFO_LOG, "[%s] : other notifier, ignore\n", __func__);
        break;
    }
    FUNC_EXIT();
    return retval;
}
#endif

void gf_reg_screen_notify(struct gf_device *gf_dev)
{
#if 1
    gf_dev->notifier.notifier_call = gf_drm_notifier_callback;
    mtk_disp_notifier_register("gf_drm_notify", &gf_dev->notifier);
#else
    gf_dev->notifier.notifier_call = gf_fb_notifier_callback;
    fb_register_client(&gf_dev->notifier);
#endif
}

void gf_unreg_screen_notify(struct gf_device *gf_dev)
{
#if 1
    mtk_disp_notifier_unregister(&gf_dev->notifier);
#else
    fb_unregister_client(&gf_dev->notifier);
#endif
}

int gf_reg_spi_driver(void)
{	
    	int status;

	if(gf_spi_dev)
		return 0;
	status = spi_register_driver(&gf_spi_driver);
    	if (status < 0) {
        gf_debug(ERR_LOG, "%s, Failed to register SPI driver.\n", __func__);
    	}
	return status;
}

void gf_un_reg_spi_driver(void)
{
	if(gf_spi_dev == NULL)
		return;
    	spi_unregister_driver(&gf_spi_driver);
}

void gf_power_on(struct gf_device *gf_dev)
{
    int rc = 0;
#ifdef GF_POWER_GPIO
    rc = gf_power_on_by_gpio(gf_dev);
#elif defined(GF_POWER_EXT_LDO)
    rc = gf_power_on_by_exldo(gf_dev);
#elif defined(GF_POWER_PMIC_LDO)
    rc = gf_power_on_by_ldo(gf_dev);
#else
    gf_debug(DEBUG_LOG, "---- No power control method selected----\n");
#endif
    mdelay(5);
    gf_hw_reset(gf_dev, 0);
    if (rc) {
        gf_debug(DEBUG_LOG, "---- power on failed rc = %d ----\n", rc);
    } else {
        gf_debug(DEBUG_LOG, "---- power on ok  ----\n");
    }
}

void gf_power_off(struct gf_device *gf_dev)
{
    int rc = 0;
#ifdef GF_POWER_GPIO
    rc = gf_power_off_by_gpio(gf_dev);
#elif defined(GF_POWER_EXT_LDO)
    rc = gf_power_off_by_exldo(gf_dev);
#elif defined(GF_POWER_PMIC_LDO)
    rc = gf_power_off_by_ldo(gf_dev);
#else
    gf_debug(DEBUG_LOG, "---- No power control method selected----\n");
#endif
    if (rc) {
        gf_debug(DEBUG_LOG, "---- power off failed rc = %d ----\n", rc);
    } else {
        gf_debug(DEBUG_LOG, "---- power off ok  ----\n");
    }
}

#ifdef GF_POWER_GPIO
static int gf_power_on_by_gpio(struct gf_device *gf_dev)
    int rc = 0;
    #ifndef
        rc = gpio_direction_output(gf_dev->avdd_gpio, 1);
    #else
        if (!IS_ERR(gf_dev->pins_vdd_low))
            rc = pinctrl_select_state(gf_dev->pinctrl, gf_dev->pins_vdd_low);
    #endif
    gf_debug(DEBUG_LOG, "set avdd_gpio on,ret = %d",rc);
    return rc;
}
static int gf_power_off_by_gpio(struct gf_device *gf_dev)
{
    int rc = 0;
    #ifndef GF_SUPPORT_PINCTRL
        gpio_direction_output(gf_dev->avdd_gpio, 0);
    #else
        if (!IS_ERR(gf_dev->pins_vdd_high))
            pinctrl_select_state(gf_dev->pinctrl, gf_dev->pins_vdd_high);
    #endif
    gf_debug(DEBUG_LOG, "set avdd_gpio off,ret = %d",rc);
    return rc;
}
#elif defined(GF_POWER_EXT_LDO)
static int gf_power_on_by_exldo(struct gf_device *gf_dev)
{
    int rc = 0;
    rc = wl2868c_set_ldo_enable(LDO4, 3000);
    gf_debug(DEBUG_LOG, "---- power_on external ldo ---- rc = %d\n", rc);
    return rc;
}
static int gf_power_off_by_exldo(struct gf_device *gf_dev)
{
    int rc = 0;
    rc = wl2868c_set_ldo_disable(LDO4);
    gf_debug(DEBUG_LOG, "---- power_off external ldo ---- rc = %d\n", rc);
    return rc;
}
#elif defined(GF_POWER_PMIC_LDO)
static int gf_power_on_by_ldo(struct gf_device *gf_dev)
{
    int rc = 0;
    if (NULL == gf_dev->vdd) {
        gf_dev->vdd = regulator_get(&gf_dev->pldev->dev, "vdd");
        if (IS_ERR(gf_dev->vdd)) {
            gf_debug(DEBUG_LOG, "---- unable to get vdd ----\n");
            return -1;
        } else {
            gf_debug(DEBUG_LOG, "---- get vdd ok  ----\n");
        }
    }
    if (NULL != gf_dev->vdd) {
        if (regulator_is_enabled(gf_dev->vdd)) {
            gf_debug(DEBUG_LOG, "---- vdd is already enabled  ----\n");
            return 0;
        }
        rc = regulator_set_load(gf_dev->vdd, 600000);
        if (rc < 0) {
            gf_debug(DEBUG_LOG, "---- unable to regulator_set_load ----\n");
        }
        if (regulator_count_voltages(gf_dev->vdd) > 0) {
            rc = regulator_set_voltage(gf_dev->vdd, 3000000, 3000000);
            if (rc) {
                gf_debug(DEBUG_LOG, "---- unable to regulator_set_voltage ----\n");
                //return 0;
            }
        }
        rc = regulator_enable(gf_dev->vdd);
    }
    return rc;
}
static int gf_power_off_by_ldo(struct gf_device *gf_dev)
{
    int rc = 0;
    if (NULL != gf_dev->vdd) {
        rc = regulator_set_load(gf_dev->vdd, 0);
        if (rc < 0) {
            gf_debug(DEBUG_LOG, "---- unable to regulator_set_load 0 ----\n");
        }
        if (regulator_is_enabled(gf_dev->vdd)) {
            regulator_disable(gf_dev->vdd);
            gf_debug(DEBUG_LOG, "---- regulator_disable  ----\n");
        }
    }
    return rc;
}
#endif
