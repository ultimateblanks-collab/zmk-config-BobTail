#define DT_DRV_COMPAT zmk_behavior_pmw3610_cpi

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>

#include <drivers/behavior.h>
#include <zmk/behavior.h>

#include <dt-bindings/zmk/pmw3610_cpi.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

/* ultimateblanks-collab/zmk-pmw3610-driver（claude/runtime-cpi）の pmw3610_attr_set() が
 * 受け付ける属性。val1 に CPI（200 の倍数）を入れる */
#define PMW3610_ATTR_CPI SENSOR_ATTR_PRIV_START

/* PMW3610 の CPI は 200 刻み */
#define PMW3610_CPI_UNIT 200

#if DT_HAS_COMPAT_STATUS_OKAY(pixart_pmw3610)
#define SENSOR_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(pixart_pmw3610)
#define SENSOR_DEV DEVICE_DT_GET(SENSOR_NODE)
/* 起動時の CPI は BobTail_R.conf の CONFIG_PMW3610_CPI */
#define SENSOR_DEFAULT_CPI CONFIG_PMW3610_CPI
#else
/* センサーが無い側ではビルドだけ通し、実行時は何もしない */
#define SENSOR_DEV NULL
#define SENSOR_DEFAULT_CPI 600
#endif

struct behavior_pmw3610_cpi_config {
    uint16_t step;
    uint16_t min;
    uint16_t max;
};

struct behavior_pmw3610_cpi_data {
    uint16_t default_cpi;
    uint16_t current_cpi; /* センサーに実際に書き込めた CPI */
    uint16_t target_cpi;  /* キー操作で決まった、これから書き込む CPI */
    struct k_spinlock lock;
    struct k_work apply_work;
    const struct device *dev;
};

/* センサーへの書き込みは system workqueue で行う。
 * ドライバのモーション読み出しも同じキューなので、SPI アクセスが直列になる。 */
static void apply_cpi_work(struct k_work *work) {
    struct behavior_pmw3610_cpi_data *data =
        CONTAINER_OF(work, struct behavior_pmw3610_cpi_data, apply_work);
    const struct device *sensor = SENSOR_DEV;

    if (sensor == NULL || !device_is_ready(sensor)) {
        LOG_ERR("PMW3610 sensor is not available");
        return;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    uint16_t target = data->target_cpi;
    uint16_t current = data->current_cpi;
    k_spin_unlock(&data->lock, key);

    if (target == current) {
        return;
    }

    struct sensor_value val = {.val1 = target, .val2 = 0};
    int ret = sensor_attr_set(sensor, SENSOR_CHAN_ALL, (enum sensor_attribute)PMW3610_ATTR_CPI,
                              &val);

    if (ret < 0) {
        LOG_ERR("Failed to set PMW3610 CPI to %d: %d", target, ret);
        /* 失敗したので、次のキー操作が実際の値から計算されるように戻す */
        key = k_spin_lock(&data->lock);
        data->target_cpi = data->current_cpi;
        k_spin_unlock(&data->lock, key);
        return;
    }

    key = k_spin_lock(&data->lock);
    data->current_cpi = target;
    k_spin_unlock(&data->lock, key);
    LOG_INF("PMW3610 CPI set to %d", target);
}

static int behavior_pmw3610_cpi_init(const struct device *dev) {
    const struct behavior_pmw3610_cpi_config *cfg = dev->config;
    struct behavior_pmw3610_cpi_data *data = dev->data;

    uint16_t cpi = (SENSOR_DEFAULT_CPI / PMW3610_CPI_UNIT) * PMW3610_CPI_UNIT;

    cpi = CLAMP(cpi, cfg->min, cfg->max);
    data->default_cpi = cpi;
    data->current_cpi = cpi;
    data->target_cpi = cpi;
    data->dev = dev;
    k_work_init(&data->apply_work, apply_cpi_work);
    return 0;
}

static int on_pmw3610_cpi_binding_pressed(struct zmk_behavior_binding *binding,
                                          struct zmk_behavior_binding_event event) {
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    const struct behavior_pmw3610_cpi_config *cfg = dev->config;
    struct behavior_pmw3610_cpi_data *data = dev->data;

    if (SENSOR_DEV == NULL) {
        LOG_ERR("PMW3610 sensor is not available");
        return -ENODEV;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    /* 書き込み待ちの値があればそれを基準にする（連打しても取りこぼさない） */
    uint16_t base = data->target_cpi;
    uint16_t next = base;
    int ret = 0;

    switch (binding->param1) {
    case CPI_INC:
        next = MIN((uint32_t)base + cfg->step, cfg->max);
        break;
    case CPI_DEC:
        next = (base > cfg->min + cfg->step) ? base - cfg->step : cfg->min;
        break;
    case CPI_RESET:
        next = data->default_cpi;
        break;
    default:
        ret = -ENOTSUP;
        break;
    }

    if (ret == 0) {
        data->target_cpi = next;
    }
    k_spin_unlock(&data->lock, key);

    if (ret < 0) {
        LOG_ERR("Unknown CPI command: %d", binding->param1);
        return ret;
    }

    if (next == base) {
        LOG_INF("PMW3610 CPI stays at %d", base);
        return ZMK_BEHAVIOR_OPAQUE;
    }

    k_work_submit(&data->apply_work);
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_pmw3610_cpi_binding_released(struct zmk_behavior_binding *binding,
                                           struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)

/* ZMK Studio からキーに割り当てられるようにするパラメータ情報 */
static const struct behavior_parameter_value_metadata param1_values[] = {
    {.display_name = "CPI Up", .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE, .value = CPI_INC},
    {.display_name = "CPI Down", .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE, .value = CPI_DEC},
    {.display_name = "CPI Reset", .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE, .value = CPI_RESET},
};

static const struct behavior_parameter_metadata_set metadata_set = {
    .param1_values = param1_values,
    .param1_values_len = ARRAY_SIZE(param1_values),
};

static const struct behavior_parameter_metadata_set metadata_sets[] = {metadata_set};

static const struct behavior_parameter_metadata metadata = {
    .sets_len = ARRAY_SIZE(metadata_sets),
    .sets = metadata_sets,
};

#endif /* CONFIG_ZMK_BEHAVIOR_METADATA */

static const struct behavior_driver_api behavior_pmw3610_cpi_driver_api = {
    /* トラックボールは中央側（右手）に接続されている */
    .locality = BEHAVIOR_LOCALITY_CENTRAL,
    .binding_pressed = on_pmw3610_cpi_binding_pressed,
    .binding_released = on_pmw3610_cpi_binding_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .parameter_metadata = &metadata,
#endif
};

#define PMW3610_CPI_INST(n)                                                                        \
    BUILD_ASSERT(DT_INST_PROP(n, cpi_min) <= DT_INST_PROP(n, cpi_max),                             \
                 "cpi-min must not be greater than cpi-max");                                      \
    static struct behavior_pmw3610_cpi_data behavior_pmw3610_cpi_data_##n = {};                    \
    static const struct behavior_pmw3610_cpi_config behavior_pmw3610_cpi_config_##n = {            \
        .step = DT_INST_PROP(n, cpi_step),                                                         \
        .min = DT_INST_PROP(n, cpi_min),                                                           \
        .max = DT_INST_PROP(n, cpi_max),                                                           \
    };                                                                                             \
    BEHAVIOR_DT_INST_DEFINE(n, behavior_pmw3610_cpi_init, NULL, &behavior_pmw3610_cpi_data_##n,    \
                            &behavior_pmw3610_cpi_config_##n, POST_KERNEL,                         \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                                   \
                            &behavior_pmw3610_cpi_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PMW3610_CPI_INST)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
