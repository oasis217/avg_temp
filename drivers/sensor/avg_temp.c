/*
    sensorhub,avg-temp - a moving average over an underlying temperature
    sensor. Packaged as a reusable tree out-of-tree module. 


*/


/* “This driver source file is for devicetree nodes with this compatible. */
#include "zephyr/devicetree.h"
#include <sys/errno.h>
#define DT_DRV_COMPAT   sensorhub_avg_temp


#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(avg_temp, CONFIG_SENSOR_LOG_LEVEL);

#define AVG_TEMP_MAX_WINDOW 16

/* Compile time configuration (const, lives in flash) from device tree */
struct avg_temp_config {
    const struct device *source;    /* the underlying sensor (from the phandle) */
    uint8_t             window;     /* moving average window size */
};

/* Runtime state (mutable, lives in RAM) */
struct avg_temp_data {
    struct  k_mutex lock;
#if defined(CONFIG_AVG_TEMP_MODE_SMA)
    int32_t ring[AVG_TEMP_MAX_WINDOW];
    int8_t  head;
#endif 
    uint8_t count;
    int32_t avg_temp;
};


static void avg_temp_accumulate(const struct avg_temp_config *cfg, struct avg_temp_data *data, int32_t temp_val) {

#if defined(CONFIG_AVG_TEMP_MODE_EMA)
    /* Exponential moving average: 
         avg += (sample - avg)/ window
    */
    if(data->count == 0) {
        data->avg_temp = temp_val;
        data->count = 1;
    } else {
        data->avg_temp += (temp_val - data->avg_temp) / cfg->window;
    }

#else 
        data->ring[data->head] = temp_val;
        data->head = (data->head + 1) % cfg->window;
        if(data->count < cfg->window) {
            data->count++;
        }

        int64_t sum = 0;
        for(uint8_t i=0; i<data->count;i++) {
            sum += data->ring[i];
        }
        data->avg_temp = (int32_t)(sum / data->count);

#endif 


}


static int avg_temp_sample_fetch(const struct device *dev, enum sensor_channel chan) {

    const struct avg_temp_config *cfg = dev->config;
    struct avg_temp_data *data = dev->data;
    struct sensor_value v;
    int rc;

    if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_DIE_TEMP) {
        return -ENOTSUP;
    }

    /* Read the underlying sensor through the same uniform api */
    rc = sensor_sample_fetch(cfg->source);
    if (rc == 0) {
        rc = sensor_channel_get(cfg->source,SENSOR_CHAN_DIE_TEMP,&v);
    }
    if (rc != 0) {
        return rc;
    }

    /* Push the newest reading into the ring buffer */
    k_mutex_lock(&data->lock,K_FOREVER);
    avg_temp_accumulate(cfg,data,(int32_t)sensor_value_to_milli(&v));
    k_mutex_unlock(&data->lock);


    return 0;
}



static int avg_temp_channel_get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val) {

    struct avg_temp_data *data = dev->data;
    int32_t m;

    if(chan != SENSOR_CHAN_DIE_TEMP) {
        return -ENOTSUP;
    }

    k_mutex_lock(&data->lock,K_FOREVER);
    m = data->avg_temp;
    k_mutex_unlock(&data->lock);

    val->val1 = m / 1000;
    val->val2 = (m % 1000) * 1000;
    return 0;
}



static const struct sensor_driver_api avg_temp_api = {
    .sample_fetch = avg_temp_sample_fetch,
    .channel_get = avg_temp_channel_get,
};


/* Below init function runs after kernel has started, see below POST_KERNEL and priority */
static int avg_temp_init(const struct device *dev) {

    const struct avg_temp_config *cfg = dev->config;
    struct avg_temp_data *data = dev->data;

    if(!device_is_ready(cfg->source)) {
        LOG_ERR("source sensor %s not ready",cfg->source->name);
        return -ENODEV;
    }

    /* Initiate a per dts node mutex */
    k_mutex_init(&data->lock);

    LOG_INF("avg-temp ready (window %u, source %s)", cfg->window, cfg->source->name);
    return 0;

}


#define AVG_TEMP_INIT(inst)                                              \
    BUILD_ASSERT(DT_INST_PROP(inst, window_size) >= 1 &&                 \
                 DT_INST_PROP(inst, window_size) <= CONFIG_AVG_TEMP_MAX_WINDOW, \
                 "window size must be between 1 and 16");                \
                                                                         \
    static struct avg_temp_data avg_temp_data_##inst;                    \
                                                                         \
    static const struct avg_temp_config avg_temp_config_##inst = {       \
        .source = DEVICE_DT_GET(DT_INST_PHANDLE(inst, source)),          \
        .window = DT_INST_PROP(inst, window_size),                       \
    };                                                                   \
                                                                         \
    DEVICE_DT_INST_DEFINE(inst,                                          \
                          avg_temp_init,                                  \
                          NULL,                                           \
                          &avg_temp_data_##inst,                          \
                          &avg_temp_config_##inst,                        \
                          POST_KERNEL,                                    \
                          CONFIG_SENSOR_INIT_PRIORITY,                   \
                          &avg_temp_api);

DT_INST_FOREACH_STATUS_OKAY(AVG_TEMP_INIT)
                            














