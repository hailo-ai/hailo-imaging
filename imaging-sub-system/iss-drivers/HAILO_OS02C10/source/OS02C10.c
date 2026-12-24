/****************************************************************************
 *
 * The MIT License (MIT)
 *
 * Copyright (c) 2014-2023 Vivante Corporation
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 ****************************************************************************/

#include <common/return_codes.h>
#include <ebase/builtins.h>
#include <ebase/types.h>
#include <common/misc.h>
#include <errno.h>
#include <fcntl.h>
#include <float.h>
#include <isi/isi.h>
#include <isi/isi_iss.h>
#include <isi/isi_priv.h>
#include <limits.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "OS02C10_priv.h"
#include "vvsensor.h"

CREATE_TRACER(OS02C10_INFO, "OS02C10: ", INFO, 1)
CREATE_TRACER(OS02C10_WARN, "OS02C10: ", WARNING, 1)
CREATE_TRACER(OS02C10_ERROR, "OS02C10: ", ERROR, 1)
CREATE_TRACER(OS02C10_DEBUG, "OS02C10: ", INFO, 1)

#define LOG_ERROR(...) TRACE(OS02C10_ERROR, __VA_ARGS__)

/*
 * The sensor registers are written over I2C from user space, as in the Sony
 * drivers. The os02c10 kernel driver powers the sensor, loads the mode and
 * writes its own control values (mode defaults) at every stream start, after
 * IsiSetStreamingIss(1). Nothing is written before that; the first exposure
 * update of a stream writes the cached VTS, HCG and exposure (Resync).
 */

/* I2C: 16-bit register address, values big endian */
#define OS02C10_TRANSFER_BUFFER_LENGTH 5 /* address + up to 3 value bytes */
/* Sensor returns EREMOTEIO while in runtime_suspend; retry briefly
 * until power-on completes (~20ms). */
#define OS02C10_I2C_READ_MAX_ATTEMPTS 3
#define OS02C10_I2C_READ_RETRY_INTERVAL_US 10000

/* SDR: no group hold (0x3208): a second launch in one frame drops the pending group */
#define OS02C10_REG_EXPOSURE 0x3501 /* rows, 16 bit */
#define OS02C10_REG_AGAIN 0x3508 /* 4.4 in bits [11:4] */
#define OS02C10_REG_DGAIN 0x350a /* 4.10 in bits [19:6] */
#define OS02C10_REG_VTS 0x380e /* 16 bit */
/* HDR short exposure channel, same formats as the long one */
#define OS02C10_REG_EXPOSURE_SHORT 0x3541
#define OS02C10_REG_AGAIN_SHORT 0x3548
#define OS02C10_REG_DGAIN_SHORT 0x354a
/* Group hold: record start/end of group n, quick launch (a delayed launch, 0xa0, blacks out one HDR frame) */
#define OS02C10_REG_GROUP_HOLD 0x3208
#define OS02C10_GROUP_HOLD_START 0x00
#define OS02C10_GROUP_HOLD_END 0x10
#define OS02C10_GROUP_LAUNCH 0xe0
#define OS02C10_REG_TEST_PATTERN_L 0x5080
#define OS02C10_REG_TEST_PATTERN_LCG 0x50c0
#define OS02C10_REG_TEST_PATTERN_VS 0x5100
#define OS02C10_TEST_PATTERN_ENABLE 0x80 /* mode 0: colour bars */
/* Conversion gain pair, timing control block */
#define OS02C10_REG_CONV_GAIN 0x376c
#define OS02C10_CONV_GAIN_LCG 0x10
#define OS02C10_CONV_GAIN_HCG 0x00
#define OS02C10_CONV_GAIN_SHORT_LCG 0x20 /* HDR; 0x3c55 stays at the mode value */
#define OS02C10_REG_CONV_GAIN_AUX 0x3c55
#define OS02C10_CONV_GAIN_AUX_LCG 0x08
#define OS02C10_CONV_GAIN_AUX_HCG 0xcb
/* HCG/LCG signal ratio measured on the bench (DCG ratio, OTP 0x73fe) */
#define OS02C10_HCG_FACTOR 4.25f

/* Kernel driver mode: HTS in SCLK cycles, SCLK 54 MHz, VTS 1250 for 30 fps */
#define OS02C10_SCLK_HZ 54000000
#define OS02C10_HTS 1440
#define OS02C10_VTS_30FPS 1250
#define OS02C10_VTS_MAX 0xffff
#define OS02C10_EXPOSURE_MARGIN 8 /* exposure <= VTS - 8 rows */
#define OS02C10_EXP_MIN_LINES 1
#define OS02C10_EXP_KERNEL_DEFAULT 1000 /* kernel EXPOSURE default */
#define OS02C10_HTS_TO_ONE_LINE_EXP_NS(hts) \
    (((unsigned long long)(hts) * 1000000000ULL) / OS02C10_SCLK_HZ)
#define OS02C10_ONE_LINE_EXP_TIME_NS OS02C10_HTS_TO_ONE_LINE_EXP_NS(OS02C10_HTS)

/*
 * HDR, 2-exposure staggered: a row holds both exposures (HTS 750 + 750). The
 * short rows trail the long ones by short exposure + 4 rows, which must fit the
 * ISP's 63-row buffer, so the short exposure is 1..59 rows. Long + short stay
 * 10 rows below VTS.
 */
#define OS02C10_HDR_HTS 1500
#define OS02C10_HDR_VTS_30FPS 1200
#define OS02C10_HDR_EXPOSURE_MARGIN 10
#define OS02C10_STG_DELAY 4
#define OS02C10_EXP_SHORT_MAX 59
#define OS02C10_EXP_SHORT_KERNEL_DEFAULT 32 /* kernel exposure_short default */
#define OS02C10_HDR_ONE_LINE_EXP_TIME_NS OS02C10_HTS_TO_ONE_LINE_EXP_NS(OS02C10_HDR_HTS)

/* Checked by the kernel driver at probe (0x300a/0x300b) */
#define OS02C10_CHIP_ID 0x5302

/* ANALOGUE_GAIN 16..248 (1x..15.5x), DIGITAL_GAIN 1024..16383 (1x..15.999x) */
#define OS02C10_AGAIN_ONE 16
#define OS02C10_AGAIN_MAX 248
#define OS02C10_DGAIN_ONE 1024
#define OS02C10_DGAIN_MAX 16383
#define OS02C10_GAIN_ACCURACY OS02C10_DGAIN_ONE
#define OS02C10_MAX_GAIN \
    ((OS02C10_AGAIN_MAX * OS02C10_DGAIN_MAX) / OS02C10_AGAIN_ONE)
#define OS02C10_MIN_GAIN_STEP (1.0f / OS02C10_DGAIN_ONE)

#define OS02C10_IRIS_MIN_VAL 1
#define OS02C10_IRIS_MAX_VAL 1

#define OS02C10_RES_FHD_WIDTH 1920
#define OS02C10_RES_FHD_HEIGHT 1080

static FlickerModePeaksPerSec flickerPeaksPerSecMap[] = {
    { ISI_AE_ANTIBANDING_MODE_OFF, 0 },
    { ISI_AE_ANTIBANDING_MODE_50HZ, 100 },
    { ISI_AE_ANTIBANDING_MODE_60HZ, 120 },
    { ISI_AE_ANTIBANDING_MODE_AUTO, 100 }
};

/*****************************************************************************
 *Forward Declarations
*****************************************************************************/
RESULT OS02C10_IsiSetIrisIss(IsiSensorHandle_t handle, const float NewIris);

/*****************************************************************************
 *Sensor Info
*****************************************************************************/

static struct vvsensor_mode_s pos02c10_mode_info[] = {
    /* 1920x1080 @ 30fps, 12-bit, SDR */
    {
        .index = 0,
        .size = {
            .bounds_width = OS02C10_RES_FHD_WIDTH,
            .bounds_height = OS02C10_RES_FHD_HEIGHT,
            .top = 0,
            .left = 0,
            .width = OS02C10_RES_FHD_WIDTH,
            .height = OS02C10_RES_FHD_HEIGHT,
        },
        .fps = 30 * ISI_FPS_ACCURACY,
        .hdr_mode = SENSOR_MODE_LINEAR,
        .bit_width = 12,
        .bayer_pattern = BAYER_BGGR,
        .ae_info = {
            .one_line_exp_time_ns = OS02C10_ONE_LINE_EXP_TIME_NS,
            .min_integration_time = OS02C10_EXP_MIN_LINES,
            .integration_accuracy = 1,
            .max_gain = OS02C10_MAX_GAIN,
            .min_gain = OS02C10_GAIN_ACCURACY,
            .gain_accuracy = OS02C10_GAIN_ACCURACY,
            .cur_fps = 30,
            .max_integration_time = OS02C10_VTS_30FPS - OS02C10_EXPOSURE_MARGIN,
        }
    },
    /* 1920x1080 @ 30fps, 12-bit, 2-exposure staggered HDR, long on VC0, short on VC1 */
    {
        .index = 1,
        .size = {
            .bounds_width = OS02C10_RES_FHD_WIDTH,
            .bounds_height = OS02C10_RES_FHD_HEIGHT,
            .top = 0,
            .left = 0,
            .width = OS02C10_RES_FHD_WIDTH,
            .height = OS02C10_RES_FHD_HEIGHT,
        },
        .fps = 30 * ISI_FPS_ACCURACY,
        .hdr_mode = SENSOR_MODE_HDR_STITCH,
        .stitching_mode = SENSOR_STITCHING_L_AND_S,
        .bit_width = 12,
        .bayer_pattern = BAYER_BGGR,
        .ae_info = {
            .one_line_exp_time_ns = OS02C10_HDR_ONE_LINE_EXP_TIME_NS,
            .min_integration_time = OS02C10_EXP_MIN_LINES,
            .integration_accuracy = 1,
            .max_gain = OS02C10_MAX_GAIN,
            .min_gain = OS02C10_GAIN_ACCURACY,
            .gain_accuracy = OS02C10_GAIN_ACCURACY,
            .cur_fps = 30,
            /* The 3A drives the short exposure */
            .max_integration_time = OS02C10_EXP_SHORT_MAX,
        }
    },
};

static RESULT OS02C10_IsiSetPowerIss(IsiSensorHandle_t handle, bool_t on)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02C10_IsiReadRegIss(IsiSensorHandle_t handle,
                                    const uint32_t Addr, uint32_t *pValue)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    struct i2c_rdwr_ioctl_data ioctl_data;
    unsigned char out[1];
    struct i2c_msg msgs[2];
    uint8_t addr_buf[2] = { (Addr >> 8) & 0xff, Addr & 0xff };
    int ret = 0;
    int attempt;

    if (pOS02C10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    if (pValue == NULL) {
        return (RET_NULL_POINTER);
    }

    msgs[0].addr = pOS02C10Ctx->i2c_addr;
    msgs[0].flags = 0; // Write
    msgs[0].len = sizeof(addr_buf);
    msgs[0].buf = addr_buf;

    msgs[1].addr = pOS02C10Ctx->i2c_addr;
    msgs[1].flags = I2C_M_RD; // Read
    msgs[1].len = 1;
    msgs[1].buf = out;

    ioctl_data.msgs = msgs;
    ioctl_data.nmsgs = 2;

    for (attempt = 0; attempt < OS02C10_I2C_READ_MAX_ATTEMPTS; attempt++) {
        ret = ioctl(pOS02C10Ctx->i2c_fd, I2C_RDWR, &ioctl_data);
        if (ret >= 0)
            break;
        if (errno != EREMOTEIO)
            break;
        usleep(OS02C10_I2C_READ_RETRY_INTERVAL_US);
    }
    if (ret < 0) {
        TRACE(OS02C10_ERROR, "%s: I2C_RDWR ioctl failed for addr 0x%04x, error %d (%s) after %d attempt(s)\n",
              __func__, Addr, errno, strerror(errno), attempt + 1);
        return RET_FAILURE;
    }
    if (attempt > 0) {
        TRACE(OS02C10_INFO, "%s: I2C_RDWR ioctl recovered after %d EREMOTEIO retries (addr 0x%04x)\n",
              __func__, attempt, Addr);
    }

    *pValue = out[0];
    return RET_SUCCESS;
}

/* A value of len bytes (1..3) in one I2C transfer, so no frame latches half of it */
static RESULT OS02C10_WriteReg(OS02C10_Context_t *pOS02C10Ctx, uint32_t Addr,
                               uint32_t len, uint32_t Value)
{
    uint8_t out[OS02C10_TRANSFER_BUFFER_LENGTH];
    size_t size = len + 2;
    ssize_t write_ret;

    out[0] = (Addr >> 8) & 0xff;
    out[1] = Addr & 0xff;
    for (uint32_t i = 0; i < len; i++)
        out[2 + i] = (Value >> (8 * (len - 1 - i))) & 0xff;

    write_ret = write(pOS02C10Ctx->i2c_fd, out, size);
    if (write_ret != (ssize_t)size) {
        if (write_ret < 0) {
            TRACE(OS02C10_ERROR, "%s: I2C write to 0x%04x failed with error %d (%s)\n",
                  __func__, Addr, errno, strerror(errno));
        } else {
            TRACE(OS02C10_ERROR, "%s: I2C write incomplete. Wrote %zd of %zu bytes\n",
                  __func__, write_ret, size);
        }
        return RET_FAILURE;
    }

    return RET_SUCCESS;
}

static RESULT OS02C10_IsiWriteRegIss(IsiSensorHandle_t handle,
                                     const uint32_t Addr, const uint32_t Value)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    if (pOS02C10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    return OS02C10_WriteReg(pOS02C10Ctx, Addr, 1, Value);
}

static RESULT OS02C10_WriteGain(OS02C10_Context_t *pOS02C10Ctx, int32_t again, int32_t dgain)
{
    RESULT result;

    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_AGAIN, 2, again << 4);
    CHECK_RESULT_RET(result, "WriteGain again");
    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_DGAIN, 3, dgain << 6);
    CHECK_RESULT_RET(result, "WriteGain dgain");

    return RET_SUCCESS;
}

/*
 * Analogue gain codes change the gain in steps of 1/16 below 2x, 1/8 below 4x,
 * 1/4 below 8x and 1/2 up to 15.5x (OS02C10 datasheet table 3-4). The code is
 * rounded down to a step and the digital gain applies the remainder.
 */
static int32_t OS02C10_AgainStep(int32_t a)
{
    if (a >= 8 * OS02C10_AGAIN_ONE)
        a &= ~7;
    else if (a >= 4 * OS02C10_AGAIN_ONE)
        a &= ~3;
    else if (a >= 2 * OS02C10_AGAIN_ONE)
        a &= ~1;
    return a;
}

static void OS02C10_SplitGain(float gain, int32_t *again, int32_t *dgain)
{
    int32_t a = (int32_t)(gain * OS02C10_AGAIN_ONE);
    int32_t d;

    a = MAX(a, OS02C10_AGAIN_ONE);
    a = MIN(a, OS02C10_AGAIN_MAX);
    a = OS02C10_AgainStep(a);

    d = (int32_t)roundf(gain * OS02C10_AGAIN_ONE * OS02C10_DGAIN_ONE / a);
    d = MAX(d, OS02C10_DGAIN_ONE);
    d = MIN(d, OS02C10_DGAIN_MAX);

    *again = a;
    *dgain = d;
}

static inline float OS02C10_CtrlsToGain(int32_t again, int32_t dgain)
{
    return ((float)again / OS02C10_AGAIN_ONE) * ((float)dgain / OS02C10_DGAIN_ONE);
}

static RESULT OS02C10_UpdateFps(OS02C10_Context_t *pOS02C10Ctx, uint32_t vts)
{
    float frame_time = vts * pOS02C10Ctx->one_line_exp_time;

    if (frame_time == 0)
        return RET_FAILURE;

    pOS02C10Ctx->CurrFps = (uint32_t)(roundf(1 / frame_time)) * ISI_FPS_ACCURACY;
    return RET_SUCCESS;
}

/*
 * Anti-flicker and fps limits are set while the stream starts, before the
 * sensor is powered: VTS is then only cached, and CurrFps follows the VTS in
 * the sensor. The sensor's exposure must stay <= VTS - 8.
 */
static RESULT OS02C10_WriteVts(OS02C10_Context_t *pOS02C10Ctx, uint32_t vts)
{
    RESULT result;

    pOS02C10Ctx->vts = vts;
    if (!pOS02C10Ctx->Streaming)
        return RET_SUCCESS;

    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_VTS, 2, vts);
    CHECK_RESULT_RET(result, "WriteVts");

    result = OS02C10_UpdateFps(pOS02C10Ctx, vts);
    CHECK_RESULT_RET(result, "UpdateFps");
    return RET_SUCCESS;
}

static RESULT OS02C10_WriteExposure(OS02C10_Context_t *pOS02C10Ctx, uint32_t exp)
{
    RESULT result;

    if (!pOS02C10Ctx->Streaming)
        return RET_SUCCESS;

    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_EXPOSURE, 2, exp);
    CHECK_RESULT_RET(result, "WriteExposure");
    return RET_SUCCESS;
}

/*
 * HDR: VTS, both exposures and both gains in one group-hold record, launched at
 * once, so the sensor latches them for the same frame. Every record carries the
 * full state. Banks 0 and 1 alternate.
 */
static RESULT OS02C10_WriteHdrGroup(OS02C10_Context_t *pOS02C10Ctx)
{
    const struct {
        uint32_t addr;
        uint32_t len;
        uint32_t value;
    } regs[] = {
        { OS02C10_REG_VTS, 2, pOS02C10Ctx->vts },
        { OS02C10_REG_EXPOSURE, 2, pOS02C10Ctx->hdr_exp[0] },
        { OS02C10_REG_EXPOSURE_SHORT, 2, pOS02C10Ctx->hdr_exp[1] },
        { OS02C10_REG_AGAIN, 2, (uint32_t)pOS02C10Ctx->hdr_again[0] << 4 },
        { OS02C10_REG_DGAIN, 3, (uint32_t)pOS02C10Ctx->hdr_dgain[0] << 6 },
        { OS02C10_REG_AGAIN_SHORT, 2, (uint32_t)pOS02C10Ctx->hdr_again[1] << 4 },
        { OS02C10_REG_DGAIN_SHORT, 3, (uint32_t)pOS02C10Ctx->hdr_dgain[1] << 6 },
        /* The short exposure stays at LCG, as in the kernel driver */
        { OS02C10_REG_CONV_GAIN, 1,
          (pOS02C10Ctx->hdr_hcg_lef ? OS02C10_CONV_GAIN_HCG : OS02C10_CONV_GAIN_LCG) |
          OS02C10_CONV_GAIN_SHORT_LCG },
    };
    uint32_t group = pOS02C10Ctx->group;
    RESULT result;
    RESULT end_result;

    if (!pOS02C10Ctx->Streaming)
        return RET_SUCCESS;

    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_GROUP_HOLD, 1,
                              OS02C10_GROUP_HOLD_START | group);
    CHECK_RESULT_RET(result, "group hold start");
    for (size_t i = 0; i < ARRAY_SIZE(regs) && result == RET_SUCCESS; i++)
        result = OS02C10_WriteReg(pOS02C10Ctx, regs[i].addr, regs[i].len, regs[i].value);
    /* Always close the record, or later direct writes would go into it */
    end_result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_GROUP_HOLD, 1,
                                  OS02C10_GROUP_HOLD_END | group);
    CHECK_RESULT_RET(result, "group hold record");
    CHECK_RESULT_RET(end_result, "group hold end");
    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_GROUP_HOLD, 1,
                              OS02C10_GROUP_LAUNCH | group);
    CHECK_RESULT_RET(result, "group launch");

    pOS02C10Ctx->group = group ^ 1;
    return OS02C10_UpdateFps(pOS02C10Ctx, pOS02C10Ctx->vts);
}

static RESULT OS02C10_SetSensorModeData(OS02C10_Context_t *pOS02C10Ctx, size_t index)
{
    if (pOS02C10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    if (index >= ARRAY_SIZE(pos02c10_mode_info)) {
        TRACE(OS02C10_ERROR, "%s: Sensor mode index %zu out of range\n", __func__, index);
        return RET_OUTOFRANGE;
    }

    memcpy(&pOS02C10Ctx->SensorMode, &pos02c10_mode_info[index], sizeof(pOS02C10Ctx->SensorMode));

    return RET_SUCCESS;
}

static RESULT OS02C10_IsiCreateIss(IsiSensorInstanceConfig_t *pConfig)
{
    RESULT result = RET_SUCCESS;
    OS02C10_Context_t *pOS02C10Ctx;
    char i2c_file_path[PATH_MAX];

    memset(i2c_file_path, 0, PATH_MAX);

    if (!pConfig || !pConfig->pSensor)
        return (RET_NULL_POINTER);

    pOS02C10Ctx = (OS02C10_Context_t *)malloc(sizeof(OS02C10_Context_t));
    if (!pOS02C10Ctx) {
        return (RET_OUTOFMEM);
    }

    MEMSET(pOS02C10Ctx, 0, sizeof(OS02C10_Context_t));
    pOS02C10Ctx->i2c_fd = -1;

    result = HalAddRef(pConfig->HalHandle);
    if (result != RET_SUCCESS) {
        goto error_free_ctx;
    }

    pOS02C10Ctx->IsiCtx.HalHandle = pConfig->HalHandle;
    pOS02C10Ctx->IsiCtx.pSensor = pConfig->pSensor;
    pOS02C10Ctx->Configured = BOOL_FALSE;
    pOS02C10Ctx->Streaming = BOOL_FALSE;
    pOS02C10Ctx->TestPattern = BOOL_FALSE;
    pOS02C10Ctx->hcg_factor = OS02C10_HCG_FACTOR;
    pOS02C10Ctx->hdr_ratio = 1.0f;

    result = OS02C10_SetSensorModeData(pOS02C10Ctx, pConfig->SensorModeIndex);
    if (result != RET_SUCCESS) {
        TRACE(OS02C10_ERROR, "%s: Set sensor mode data failed! (%d)\n", __func__, result);
        goto error_hal_del_ref;
    }

    TRACE(OS02C10_INFO, "%s - sensor i2c bus: %d, sensor i2c addr: 0x%x\n", __func__,
          pConfig->I2cBusNum, pConfig->SlaveAddr);
    pOS02C10Ctx->i2c_addr = pConfig->SlaveAddr;

    sprintf(i2c_file_path, "/dev/i2c-%d", pConfig->I2cBusNum);
    pOS02C10Ctx->i2c_fd = open(i2c_file_path, O_RDWR);
    if (pOS02C10Ctx->i2c_fd < 0) {
        TRACE(OS02C10_ERROR, "%s: unable to open /dev/i2c-%d, error %d (%s)\n",
              __func__, pConfig->I2cBusNum, errno, strerror(errno));
        result = RET_FAILURE;
        goto error_hal_del_ref;
    }

    if (ioctl(pOS02C10Ctx->i2c_fd, I2C_SLAVE_FORCE, pOS02C10Ctx->i2c_addr) < 0) {
        TRACE(OS02C10_ERROR, "%s: unable to set I2C_SLAVE_FORCE on /dev/i2c-%d, error %d (%s)\n",
              __func__, pConfig->I2cBusNum, errno, strerror(errno));
        result = RET_FAILURE;
        goto error_close_i2c_fd;
    }

    if (pConfig->I2cAfBusNum >= 0) {
        TRACE(OS02C10_WARN, "%s: af i2c bus %d ignored, no AF support\n", __func__,
              pConfig->I2cAfBusNum);
    }
    pOS02C10Ctx->SensorMode.af_mode = ISI_SENSOR_AF_MODE_NOTSUPP;

    pConfig->hSensor = (IsiSensorHandle_t)pOS02C10Ctx;

    return (result);

error_close_i2c_fd:
    close(pOS02C10Ctx->i2c_fd);
error_hal_del_ref:
    (void)HalDelRef(pConfig->HalHandle);
error_free_ctx:
    free(pOS02C10Ctx);
    pOS02C10Ctx = NULL;
    return (result);
}

static RESULT OS02C10_IsiReleaseIss(IsiSensorHandle_t handle)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    RESULT cur_result = RET_SUCCESS;

    if (pOS02C10Ctx == NULL)
        return (RET_WRONG_HANDLE);

    cur_result = OS02C10_IsiSetStreamingIss(pOS02C10Ctx, BOOL_FALSE);
    UPDATE_RESULT_LOG(result, cur_result, "SetStreaming off");
    cur_result = OS02C10_IsiSetPowerIss(pOS02C10Ctx, BOOL_FALSE);
    UPDATE_RESULT_LOG(result, cur_result, "SetPower off");
    (void)HalDelRef(pOS02C10Ctx->IsiCtx.HalHandle);
    close(pOS02C10Ctx->i2c_fd);
    MEMSET(pOS02C10Ctx, 0, sizeof(OS02C10_Context_t));
    free(pOS02C10Ctx);
    pOS02C10Ctx = NULL;
    return (result);
}

static RESULT OS02C10_IsiGetModeIss(IsiSensorHandle_t handle, IsiMode_t *pMode)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    if (pOS02C10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }
    if (pMode == NULL) {
        return (RET_NULL_POINTER);
    }
    memcpy(pMode, &(pOS02C10Ctx->SensorMode), sizeof(pOS02C10Ctx->SensorMode));

    return (RET_SUCCESS);
}

/* The kernel driver's mode follows its wide_dynamic_range control (setup scripts) */
static RESULT OS02C10_IsiSetModeIss(IsiSensorHandle_t handle, IsiMode_t *pMode)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle\n", __func__);
        return (RET_WRONG_HANDLE);
    }
    if (pMode == NULL) {
        return (RET_NULL_POINTER);
    }

    if (pMode->index >= ARRAY_SIZE(pos02c10_mode_info)) {
        TRACE(OS02C10_ERROR, "%s: Unsupported sensor mode %u\n", __func__, pMode->index);
        return (RET_NOTSUPP);
    }

    return (RET_SUCCESS);
}

static RESULT OS02C10_IsiHalEnumModeIss(HalHandle_t HalHandle, IsiEnumMode_t *pEnumMode)
{
    HalContext_t *pHalCtx = HalHandle;
    if (pHalCtx == NULL || pEnumMode == NULL) {
        return RET_NULL_POINTER;
    }

    if (pEnumMode->index >= ARRAY_SIZE(pos02c10_mode_info))
        return RET_OUTOFRANGE;

    for (uint32_t i = 0; i < ARRAY_SIZE(pos02c10_mode_info); i++) {
        if (pos02c10_mode_info[i].index == pEnumMode->index) {
            memcpy(&pEnumMode->mode, &pos02c10_mode_info[i], sizeof(IsiMode_t));
            return RET_SUCCESS;
        }
    }

    return RET_NOTSUPP;
}

static RESULT OS02C10_IsiEnumModeIss(IsiSensorHandle_t handle, IsiEnumMode_t *pEnumMode)
{
    RESULT result = RET_SUCCESS;
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    if (pOS02C10Ctx == NULL || pOS02C10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_NULL_POINTER;
    }

    result = OS02C10_IsiHalEnumModeIss(pOS02C10Ctx->IsiCtx.HalHandle, pEnumMode);
    CHECK_RESULT_RET(result, "sensor enum mode");

    return result;
}

static RESULT OS02C10_IsiGetCapsIss(IsiSensorHandle_t handle, IsiCaps_t *pCaps)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;

    if (pOS02C10Ctx == NULL)
        return (RET_WRONG_HANDLE);

    if (pCaps == NULL) {
        return (RET_NULL_POINTER);
    }

    if (!pOS02C10Ctx->Configured) {
        result = OS02C10_IsiSetupIss(handle, pCaps);
        CHECK_RESULT_RET(result, "Setup");
    }

    pCaps->BusWidth = pOS02C10Ctx->SensorMode.bit_width;
    pCaps->Mode = ISI_MODE_BAYER;
    pCaps->FieldSelection = ISI_FIELDSEL_BOTH;
    pCaps->YCSequence = ISI_YCSEQ_YCBYCR;
    pCaps->Conv422 = ISI_CONV422_COSITED;
    pCaps->BPat = pOS02C10Ctx->SensorMode.bayer_pattern;
    pCaps->HPol = ISI_HPOL_REFPOS;
    pCaps->VPol = ISI_VPOL_POS;
    pCaps->Edge = ISI_EDGE_RISING;
    pCaps->Resolution.width = pOS02C10Ctx->SensorMode.size.width;
    pCaps->Resolution.height = pOS02C10Ctx->SensorMode.size.height;
    pCaps->SmiaMode = ISI_SMIA_OFF;
    pCaps->MipiLanes = ISI_MIPI_4LANES;
    pCaps->MipiMode = ISI_MIPI_MODE_RAW_12;

    TRACE(OS02C10_INFO, "got caps - width %d height %d buswidth %d\n",
          pCaps->Resolution.width, pCaps->Resolution.height, pCaps->BusWidth);
    return (result);
}

/* The sensor is off here; it starts each stream with the kernel driver's control defaults */
static RESULT OS02C10_AecSetModeParameters(OS02C10_Context_t *pOS02C10Ctx)
{
    pOS02C10Ctx->AecIntegrationTimeIncrement = pOS02C10Ctx->one_line_exp_time;
    pOS02C10Ctx->AecMinIntegrationTime =
        pOS02C10Ctx->one_line_exp_time * pOS02C10Ctx->MinIntegrationLine;
    pOS02C10Ctx->AecMaxIntegrationTime =
        pOS02C10Ctx->one_line_exp_time * pOS02C10Ctx->MaxIntegrationLine;
    pOS02C10Ctx->AecGainIncrement = OS02C10_MIN_GAIN_STEP;

    pOS02C10Ctx->vts = pOS02C10Ctx->original_vts;
    pOS02C10Ctx->AecCurIntegrationTime = OS02C10_EXP_KERNEL_DEFAULT * pOS02C10Ctx->one_line_exp_time;
    pOS02C10Ctx->AecCurGain = pOS02C10Ctx->AecMinGain;
    pOS02C10Ctx->hcg_lef = false;
    pOS02C10Ctx->hdr_hcg_lef = false;

    if (pOS02C10Ctx->enableHdr) {
        pOS02C10Ctx->hdr_exp[0] = OS02C10_EXP_KERNEL_DEFAULT;
        pOS02C10Ctx->hdr_exp[1] = OS02C10_EXP_SHORT_KERNEL_DEFAULT;
        for (int i = 0; i < 2; i++) {
            pOS02C10Ctx->hdr_again[i] = OS02C10_AGAIN_ONE;
            pOS02C10Ctx->hdr_dgain[i] = OS02C10_DGAIN_ONE;
        }
        pOS02C10Ctx->AecCurIntegrationTimeLong = pOS02C10Ctx->AecCurIntegrationTime;
        pOS02C10Ctx->AecCurGainLong = pOS02C10Ctx->AecCurGain;
        pOS02C10Ctx->AecCurIntegrationTime =
            OS02C10_EXP_SHORT_KERNEL_DEFAULT * pOS02C10Ctx->one_line_exp_time;
    }

    TRACE(OS02C10_INFO, "%s: integration time %f, gain %f, vts %u\n", __func__,
          pOS02C10Ctx->AecCurIntegrationTime, pOS02C10Ctx->AecCurGain, pOS02C10Ctx->vts);
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiSetupIss(IsiSensorHandle_t handle, const IsiCaps_t *pCaps)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;

    if (!pOS02C10Ctx) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pCaps == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid configuration (NULL pointer detected)\n", __func__);
        return (RET_NULL_POINTER);
    }

    if (pOS02C10Ctx->Streaming != BOOL_FALSE) {
        return RET_WRONG_STATE;
    }

    pOS02C10Ctx->one_line_exp_time =
        (float)(pOS02C10Ctx->SensorMode.ae_info.one_line_exp_time_ns) / 1000000000;
    pOS02C10Ctx->MaxIntegrationLine = pOS02C10Ctx->SensorMode.ae_info.max_integration_time;
    pOS02C10Ctx->MinIntegrationLine = pOS02C10Ctx->SensorMode.ae_info.min_integration_time;
    pOS02C10Ctx->gain_accuracy = pOS02C10Ctx->SensorMode.ae_info.gain_accuracy;
    pOS02C10Ctx->AecMaxGain = (float)(pOS02C10Ctx->SensorMode.ae_info.max_gain) /
                              pOS02C10Ctx->gain_accuracy;
    pOS02C10Ctx->AecMinGain = (float)(pOS02C10Ctx->SensorMode.ae_info.min_gain) /
                              pOS02C10Ctx->gain_accuracy;

    pOS02C10Ctx->AecMinIris = OS02C10_IRIS_MIN_VAL;
    pOS02C10Ctx->AecMaxIris = OS02C10_IRIS_MAX_VAL;

    pOS02C10Ctx->enableHdr = pOS02C10Ctx->SensorMode.hdr_mode != SENSOR_MODE_LINEAR;
    pOS02C10Ctx->original_vts = pOS02C10Ctx->enableHdr ? OS02C10_HDR_VTS_30FPS : OS02C10_VTS_30FPS;
    pOS02C10Ctx->unlimit_fps = 0;
    pOS02C10Ctx->unlimit_fps_vts_changed = 0;
    pOS02C10Ctx->flicker_fps_mode = ISI_AE_ANTIBANDING_MODE_OFF;

    pOS02C10Ctx->MaxFps = pOS02C10Ctx->SensorMode.fps;
    pOS02C10Ctx->CurrFps = pOS02C10Ctx->MaxFps;

    TRACE(OS02C10_INFO, "%s - width %d height %d buswidth %d, MinGain %f MaxGain %f, MaxIntegrationLine %u\n",
          __func__, pOS02C10Ctx->SensorMode.size.width, pOS02C10Ctx->SensorMode.size.height,
          pOS02C10Ctx->SensorMode.bit_width, pOS02C10Ctx->AecMinGain, pOS02C10Ctx->AecMaxGain,
          pOS02C10Ctx->MaxIntegrationLine);

    memcpy(&pOS02C10Ctx->CapsConfig, pCaps, sizeof(pOS02C10Ctx->CapsConfig));

    result = OS02C10_AecSetModeParameters(pOS02C10Ctx);
    CHECK_RESULT_RET(result, "AecSetModeParameters");

    pOS02C10Ctx->Configured = BOOL_TRUE;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiCheckConnectionIss(IsiSensorHandle_t handle)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02C10_IsiGetRevisionIss(IsiSensorHandle_t handle, uint32_t *pValue)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    if (pOS02C10Ctx == NULL) {
        return RET_NULL_POINTER;
    }

    if (!pValue)
        return (RET_NULL_POINTER);

    *pValue = OS02C10_CHIP_ID;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiSetStreamingIss(IsiSensorHandle_t handle, bool_t is_on)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    if (pOS02C10Ctx == NULL) {
        return (RET_WRONG_HANDLE);
    }

    TRACE(OS02C10_INFO, "%s: %d\n", __func__, is_on);
    pOS02C10Ctx->Streaming = is_on;
    /* The kernel powers the sensor and writes its controls after this */
    pOS02C10Ctx->Resync = is_on;

    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetGainLimitsIss(IsiSensorHandle_t handle, float *pMinGain, float *pMaxGain)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinGain == NULL) || (pMaxGain == NULL)) {
        TRACE(OS02C10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinGain = pOS02C10Ctx->AecMinGain;
    *pMaxGain = pOS02C10Ctx->AecMaxGain;

    return RET_SUCCESS;
}

static inline int OS02C10_getFlickerPeaksPerSec(IsiSensorAntibandingMode_t mode)
{
    for (size_t i = 0; i < ARRAY_SIZE(flickerPeaksPerSecMap); i++) {
        if (flickerPeaksPerSecMap[i].mode == mode) {
            return flickerPeaksPerSecMap[i].value;
        }
    }
    return 0;
}

/* VTS closest to requestedVts whose frame time is a whole number of flicker periods */
static RESULT OS02C10_getNewVtsAntiFlicker(OS02C10_Context_t *pOS02C10Ctx, uint32_t requestedVts,
                                           uint32_t *outClosestVts)
{
    uint32_t closestVts = requestedVts;
    int peaks = 0;
    int difference = INT_MAX;
    int minDifference = INT_MAX;

    if (!pOS02C10Ctx) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return RET_FAILURE;
    }

    peaks = OS02C10_getFlickerPeaksPerSec(pOS02C10Ctx->flicker_fps_mode);
    if (peaks == 0) {
        if (pOS02C10Ctx->unlimit_fps && pOS02C10Ctx->unlimit_fps_vts_changed)
            *outClosestVts = requestedVts;
        else
            *outClosestVts = pOS02C10Ctx->original_vts;
        return RET_SUCCESS;
    }

    for (int i = 1; i < peaks; ++i) {
        uint32_t candidateVts = i / (peaks * pOS02C10Ctx->one_line_exp_time);
        if (candidateVts < pOS02C10Ctx->SensorMode.size.height || candidateVts < pOS02C10Ctx->original_vts)
            continue;

        difference = abs((int)requestedVts - (int)candidateVts);
        if (difference < minDifference) {
            minDifference = difference;
            closestVts = candidateVts;
        }

        if (candidateVts > requestedVts && difference > minDifference) {
            break;
        }
    }
    *outClosestVts = closestVts;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiUnlimitFpsIss(IsiSensorHandle_t handle, float maxIntegrationTime)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (!pOS02C10Ctx) {
        return RET_NULL_POINTER;
    }

    /* HDR: VTS stays at the mode value (flicker aside), the 3A drives the short exposure */
    if (pOS02C10Ctx->enableHdr)
        return RET_SUCCESS;

    pOS02C10Ctx->unlimit_fps = 1;

    if (maxIntegrationTime < 0)
        pOS02C10Ctx->MaxIntegrationLine = OS02C10_VTS_MAX - OS02C10_EXPOSURE_MARGIN;
    else
        pOS02C10Ctx->MaxIntegrationLine =
            MIN((uint32_t)(maxIntegrationTime / pOS02C10Ctx->one_line_exp_time),
                OS02C10_VTS_MAX - OS02C10_EXPOSURE_MARGIN);
    TRACE(OS02C10_INFO, "%s: set MaxIntegrationLine to %u\n", __func__,
          pOS02C10Ctx->MaxIntegrationLine);
    pOS02C10Ctx->AecMaxIntegrationTime =
        pOS02C10Ctx->one_line_exp_time * pOS02C10Ctx->MaxIntegrationLine;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiLimitFpsIss(IsiSensorHandle_t handle)
{
    RESULT result = RET_SUCCESS;
    uint32_t current_vts = 0;
    uint32_t new_vts = 0;
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (!pOS02C10Ctx) {
        return RET_NULL_POINTER;
    }

    if (pOS02C10Ctx->enableHdr)
        return RET_SUCCESS;

    current_vts = pOS02C10Ctx->vts;

    pOS02C10Ctx->unlimit_fps = 0;
    pOS02C10Ctx->unlimit_fps_vts_changed = 0;

    new_vts = pOS02C10Ctx->original_vts;
    if (pOS02C10Ctx->flicker_fps_mode != ISI_AE_ANTIBANDING_MODE_OFF) {
        result = OS02C10_getNewVtsAntiFlicker(pOS02C10Ctx, pOS02C10Ctx->original_vts, &new_vts);
        CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
    }

    if (current_vts != new_vts) {
        uint32_t exp = roundf(pOS02C10Ctx->AecCurIntegrationTime / pOS02C10Ctx->one_line_exp_time);

        exp = MIN(exp, new_vts - OS02C10_EXPOSURE_MARGIN);
        if (new_vts < current_vts) {
            result = OS02C10_WriteExposure(pOS02C10Ctx, exp);
            CHECK_RESULT_RET(result, "WriteExposure");
        }
        result = OS02C10_WriteVts(pOS02C10Ctx, new_vts);
        CHECK_RESULT_RET(result, "WriteVts");
        pOS02C10Ctx->AecCurIntegrationTime = exp * pOS02C10Ctx->one_line_exp_time;
    }

    pOS02C10Ctx->MaxIntegrationLine = new_vts - OS02C10_EXPOSURE_MARGIN;
    TRACE(OS02C10_INFO, "%s: vts %u -> %u, MaxIntegrationLine %u\n", __func__,
          current_vts, new_vts, pOS02C10Ctx->MaxIntegrationLine);
    pOS02C10Ctx->AecMaxIntegrationTime =
        pOS02C10Ctx->one_line_exp_time * pOS02C10Ctx->MaxIntegrationLine;
    return result;
}

static RESULT OS02C10_IsiGetIrisLimitsIss(IsiSensorHandle_t handle, float *pMinIris, float *pMaxIris)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinIris == NULL) || (pMaxIris == NULL)) {
        TRACE(OS02C10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinIris = pOS02C10Ctx->AecMinIris;
    *pMaxIris = pOS02C10Ctx->AecMaxIris;

    return RET_SUCCESS;
}

static RESULT OS02C10_IsiSetIrisLimitsIss(IsiSensorHandle_t handle, float minIris, float maxIris)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    pOS02C10Ctx->AecMinIris = minIris;
    pOS02C10Ctx->AecMaxIris = maxIris;

    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetIntegrationTimeLimitsIss(IsiSensorHandle_t handle,
                                                     float *pMinIntegrationTime,
                                                     float *pMaxIntegrationTime)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinIntegrationTime == NULL) || (pMaxIntegrationTime == NULL)) {
        TRACE(OS02C10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinIntegrationTime = pOS02C10Ctx->AecMinIntegrationTime;
    *pMaxIntegrationTime = pOS02C10Ctx->AecMaxIntegrationTime;

    TRACE(OS02C10_DEBUG, "%s: min %f, max %f\n", __func__, *pMinIntegrationTime, *pMaxIntegrationTime);
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetAbsoluteIntegrationTimeLimitsIss(IsiSensorHandle_t handle,
                                                             float *pMinIntegrationTime,
                                                             float *pMaxIntegrationTime)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pMinIntegrationTime == NULL) || (pMaxIntegrationTime == NULL)) {
        TRACE(OS02C10_ERROR, "%s: NULL pointer received!!\n", __func__);
        return (RET_NULL_POINTER);
    }

    *pMinIntegrationTime = OS02C10_EXP_MIN_LINES * pOS02C10Ctx->one_line_exp_time;
    *pMaxIntegrationTime = (pOS02C10Ctx->enableHdr ? OS02C10_EXP_SHORT_MAX :
                            OS02C10_VTS_MAX - OS02C10_EXPOSURE_MARGIN) * pOS02C10Ctx->one_line_exp_time;

    return RET_SUCCESS;
}

/* Gain get functions */

static RESULT OS02C10_IsiGetGainIss(IsiSensorHandle_t handle, float *pSetGain)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pSetGain == NULL) {
        return (RET_NULL_POINTER);
    }

    *pSetGain = pOS02C10Ctx->AecCurGain;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetLongGainIss(IsiSensorHandle_t handle, float *pSetGain)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pSetGain == NULL) {
        return (RET_NULL_POINTER);
    }

    *pSetGain = pOS02C10Ctx->enableHdr ? pOS02C10Ctx->AecCurGainLong : pOS02C10Ctx->AecCurGain;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetGainIncrementIss(IsiSensorHandle_t handle, float *pIncr)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pIncr == NULL)
        return (RET_NULL_POINTER);

    *pIncr = pOS02C10Ctx->AecGainIncrement;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetIrisIncrementIss(IsiSensorHandle_t handle, float *pIncr)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pIncr == NULL)
        return (RET_NULL_POINTER);

    *pIncr = 1;
    return RET_SUCCESS;
}

/*
 * HDR: the 3A sets the short exposure and gain and asks for a long/short ratio.
 * The long exposure takes rows first (L + S <= VTS - 10) and gain for the rest;
 * the ratio actually set is returned.
 */
static RESULT OS02C10_HdrExposureControl(OS02C10_Context_t *pOS02C10Ctx, float NewGain,
                                         float NewIntegrationTime, uint8_t *pNumberOfFramesToSkip,
                                         float *pSetGain, float *pSetIntegrationTime,
                                         float *hdr_ratio)
{
    float line = pOS02C10Ctx->one_line_exp_time;
    float lef_sens = pOS02C10Ctx->hcg_lef ? pOS02C10Ctx->hcg_factor : 1.0f;
    float short_it, short_gain, long_it, long_gain, long_ev;
    uint32_t exp[2], long_max;
    int32_t again[2], dgain[2];
    RESULT result;

    if (hdr_ratio == NULL)
        return RET_NULL_POINTER;
    /* Below 1 or NaN (HDR AE not configured yet): equal exposures */
    if (!(hdr_ratio[0] >= 1.0f))
        hdr_ratio[0] = 1.0f;
    pOS02C10Ctx->hdr_ratio = hdr_ratio[0];

    exp[1] = roundf(NewIntegrationTime / line);
    exp[1] = MAX(exp[1], pOS02C10Ctx->MinIntegrationLine);
    exp[1] = MIN(exp[1], pOS02C10Ctx->MaxIntegrationLine);
    short_it = exp[1] * line;

    NewGain = MAX(NewGain, pOS02C10Ctx->AecMinGain);
    NewGain = MIN(NewGain, pOS02C10Ctx->AecMaxGain);
    OS02C10_SplitGain(NewGain, &again[1], &dgain[1]);
    short_gain = OS02C10_CtrlsToGain(again[1], dgain[1]);

    long_ev = short_it * short_gain * hdr_ratio[0] / lef_sens;
    long_max = pOS02C10Ctx->vts - OS02C10_HDR_EXPOSURE_MARGIN - exp[1];
    exp[0] = roundf(long_ev / line);
    exp[0] = MAX(exp[0], OS02C10_EXP_MIN_LINES);
    exp[0] = MIN(exp[0], long_max);
    long_it = exp[0] * line;
    long_gain = long_ev / long_it;
    long_gain = MAX(long_gain, pOS02C10Ctx->AecMinGain);
    long_gain = MIN(long_gain, pOS02C10Ctx->AecMaxGain);
    OS02C10_SplitGain(long_gain, &again[0], &dgain[0]);
    long_gain = OS02C10_CtrlsToGain(again[0], dgain[0]);

    *pNumberOfFramesToSkip = 0U;
    if (pOS02C10Ctx->Resync ||
        pOS02C10Ctx->hdr_hcg_lef != pOS02C10Ctx->hcg_lef ||
        memcmp(exp, pOS02C10Ctx->hdr_exp, sizeof(exp)) ||
        memcmp(again, pOS02C10Ctx->hdr_again, sizeof(again)) ||
        memcmp(dgain, pOS02C10Ctx->hdr_dgain, sizeof(dgain))) {
        memcpy(pOS02C10Ctx->hdr_exp, exp, sizeof(exp));
        memcpy(pOS02C10Ctx->hdr_again, again, sizeof(again));
        memcpy(pOS02C10Ctx->hdr_dgain, dgain, sizeof(dgain));
        pOS02C10Ctx->hdr_hcg_lef = pOS02C10Ctx->hcg_lef;
        pOS02C10Ctx->Resync = BOOL_FALSE;

        TRACE(OS02C10_DEBUG, "%s: long %u rows again %d dgain %d hcg %d, short %u rows again %d dgain %d, vts %u\n",
              __func__, exp[0], again[0], dgain[0], pOS02C10Ctx->hcg_lef, exp[1], again[1], dgain[1],
              pOS02C10Ctx->vts);
        result = OS02C10_WriteHdrGroup(pOS02C10Ctx);
        /* Write it all again on the next update if failed */
        if (result != RET_SUCCESS)
            pOS02C10Ctx->Resync = BOOL_TRUE;
        CHECK_RESULT_RET(result, "WriteHdrGroup");
        *pNumberOfFramesToSkip = 1U;
    }

    pOS02C10Ctx->AecCurIntegrationTime = short_it;
    pOS02C10Ctx->AecCurGain = short_gain;
    pOS02C10Ctx->AecCurIntegrationTimeLong = long_it;
    /* With HCG: ahdr takes the stitch ratio from long gain x time / short gain x time */
    pOS02C10Ctx->AecCurGainLong = long_gain * lef_sens;

    hdr_ratio[0] = (long_it * long_gain * lef_sens) / (short_it * short_gain);
    *pSetGain = short_gain;
    *pSetIntegrationTime = short_it;
    TRACE(OS02C10_DEBUG, "%s: short Ti=%f g=%f, long Ti=%f g=%f, ratio %f\n", __func__,
          short_it, short_gain, long_it, long_gain, hdr_ratio[0]);
    return RET_SUCCESS;
}

/* Gain set functions */

static RESULT OS02C10_IsiSetGainIss(IsiSensorHandle_t handle, float NewGain,
                                    float *pSetGain, float *hdr_ratio)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    int32_t again = 0, dgain = 0;

    if (pOS02C10Ctx == NULL || pOS02C10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_NULL_POINTER;
    }

    if (pSetGain == NULL) {
        return RET_NULL_POINTER;
    }

    if (pOS02C10Ctx->enableHdr) {
        float ratio[2] = { pOS02C10Ctx->hdr_ratio, 1.0f };
        float it;
        uint8_t skip;

        return OS02C10_HdrExposureControl(pOS02C10Ctx, NewGain, pOS02C10Ctx->AecCurIntegrationTime,
                                          &skip, pSetGain, &it, ratio);
    }

    NewGain = MAX(NewGain, pOS02C10Ctx->AecMinGain);
    NewGain = MIN(NewGain, pOS02C10Ctx->AecMaxGain);
    OS02C10_SplitGain(NewGain, &again, &dgain);

    TRACE(OS02C10_DEBUG, "%s: gain %f -> again %d dgain %d\n", __func__, NewGain, again, dgain);
    result = OS02C10_WriteGain(pOS02C10Ctx, again, dgain);
    CHECK_RESULT_RET(result, "WriteGain");

    pOS02C10Ctx->AecCurGain = OS02C10_CtrlsToGain(again, dgain);
    *pSetGain = pOS02C10Ctx->AecCurGain;
    TRACE(OS02C10_DEBUG, "%s: g=%f\n", __func__, *pSetGain);
    return result;
}

/* Integration time get functions */

static RESULT OS02C10_IsiGetIntegrationTimeIss(IsiSensorHandle_t handle, float *pSetIntegrationTime)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (!pOS02C10Ctx) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pSetIntegrationTime)
        return (RET_NULL_POINTER);

    *pSetIntegrationTime = pOS02C10Ctx->AecCurIntegrationTime;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetLongIntegrationTimeIss(IsiSensorHandle_t handle, float *pSetIntegrationTime)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (!pOS02C10Ctx) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pSetIntegrationTime)
        return (RET_NULL_POINTER);

    *pSetIntegrationTime = pOS02C10Ctx->enableHdr ? pOS02C10Ctx->AecCurIntegrationTimeLong :
                                                    pOS02C10Ctx->AecCurIntegrationTime;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiGetIntegrationTimeIncrementIss(IsiSensorHandle_t handle, float *pIncr)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (!pOS02C10Ctx) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pIncr)
        return (RET_NULL_POINTER);

    *pIncr = pOS02C10Ctx->AecIntegrationTimeIncrement;
    return RET_SUCCESS;
}

/* Integration time set functions */

static RESULT OS02C10_IsiSetIntegrationTimeIss(IsiSensorHandle_t handle,
                                               float NewIntegrationTime,
                                               float *pSetIntegrationTime,
                                               uint8_t *pNumberOfFramesToSkip,
                                               float *hdr_ratio)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    uint32_t exp = 0;
    uint32_t current_vts = 0;
    uint32_t new_vts = 0;
    bool_t vts_updated = BOOL_FALSE;

    if (!pOS02C10Ctx) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (!pSetIntegrationTime || !pNumberOfFramesToSkip) {
        TRACE(OS02C10_ERROR, "%s: Invalid parameter (NULL pointer detected)\n", __func__);
        return (RET_NULL_POINTER);
    }

    if (!pOS02C10Ctx->Streaming) {
        TRACE(OS02C10_ERROR, "%s: sensor not streaming\n", __func__);
        return RET_FAILURE;
    }

    if (pOS02C10Ctx->enableHdr) {
        float ratio[2] = { pOS02C10Ctx->hdr_ratio, 1.0f };
        float gain;

        return OS02C10_HdrExposureControl(pOS02C10Ctx, pOS02C10Ctx->AecCurGain, NewIntegrationTime,
                                          pNumberOfFramesToSkip, &gain, pSetIntegrationTime, ratio);
    }

    if (!pOS02C10Ctx->Resync &&
        fabs(NewIntegrationTime - pOS02C10Ctx->AecCurIntegrationTime) <= FLT_EPSILON) {
        *pNumberOfFramesToSkip = 0U;
        *pSetIntegrationTime = pOS02C10Ctx->AecCurIntegrationTime;
        return RET_SUCCESS;
    }

    exp = roundf(NewIntegrationTime / pOS02C10Ctx->one_line_exp_time);
    exp = MAX(exp, pOS02C10Ctx->MinIntegrationLine);
    exp = MIN(exp, pOS02C10Ctx->MaxIntegrationLine);

    if (pOS02C10Ctx->Resync) {
        /* First update of the stream: the sensor holds the kernel's VTS (mode default, not above the cached one) */
        result = OS02C10_WriteVts(pOS02C10Ctx, pOS02C10Ctx->vts);
        CHECK_RESULT_RET(result, "WriteVts");
        result = OS02C10_IsiSetHCGIss(pOS02C10Ctx, pOS02C10Ctx->hcg_lef, false, false);
        CHECK_RESULT_RET(result, "SetHCG");
        pOS02C10Ctx->Resync = BOOL_FALSE;
    }

    current_vts = pOS02C10Ctx->vts;

    if (pOS02C10Ctx->original_vts - OS02C10_EXPOSURE_MARGIN > pOS02C10Ctx->MaxIntegrationLine) {
        pOS02C10Ctx->MaxIntegrationLine = pOS02C10Ctx->original_vts - OS02C10_EXPOSURE_MARGIN;
        pOS02C10Ctx->AecMaxIntegrationTime =
            pOS02C10Ctx->one_line_exp_time * pOS02C10Ctx->MaxIntegrationLine;
        TRACE(OS02C10_DEBUG, "%s: set MaxIntegrationLine to %u\n", __func__,
              pOS02C10Ctx->MaxIntegrationLine);
    }

    new_vts = current_vts;
    if (exp + OS02C10_EXPOSURE_MARGIN > current_vts || current_vts > pOS02C10Ctx->original_vts) {
        /* Stretch VTS for a long exposure, shrink it back towards the original VTS otherwise */
        new_vts = MAX(exp + OS02C10_EXPOSURE_MARGIN, pOS02C10Ctx->original_vts);
        pOS02C10Ctx->unlimit_fps_vts_changed =
            new_vts > pOS02C10Ctx->original_vts && pOS02C10Ctx->unlimit_fps;

        if (pOS02C10Ctx->flicker_fps_mode != ISI_AE_ANTIBANDING_MODE_OFF) {
            result = OS02C10_getNewVtsAntiFlicker(pOS02C10Ctx, new_vts, &new_vts);
            CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
        }
        new_vts = MIN(new_vts, OS02C10_VTS_MAX);
        vts_updated = (new_vts != current_vts) && pOS02C10Ctx->unlimit_fps;
    }

    if (!vts_updated)
        new_vts = current_vts;
    exp = MIN(exp, new_vts - OS02C10_EXPOSURE_MARGIN);

    /* EXPOSURE is limited to VTS - 8: grow VTS first, shrink it last */
    if (vts_updated && new_vts > current_vts) {
        result = OS02C10_WriteVts(pOS02C10Ctx, new_vts);
        CHECK_RESULT_RET(result, "WriteVts");
    }

    TRACE(OS02C10_DEBUG, "%s: exposure %u rows, vts %u\n", __func__, exp, new_vts);
    result = OS02C10_WriteExposure(pOS02C10Ctx, exp);
    CHECK_RESULT_RET(result, "WriteExposure");

    if (vts_updated && new_vts < current_vts) {
        result = OS02C10_WriteVts(pOS02C10Ctx, new_vts);
        CHECK_RESULT_RET(result, "WriteVts");
    }

    pOS02C10Ctx->AecCurIntegrationTime = exp * pOS02C10Ctx->one_line_exp_time;
    *pNumberOfFramesToSkip = 1U;
    *pSetIntegrationTime = pOS02C10Ctx->AecCurIntegrationTime;
    TRACE(OS02C10_DEBUG, "%s: Ti=%f\n", __func__, *pSetIntegrationTime);
    return result;
}

static RESULT OS02C10_IsiExposureControlIss(IsiSensorHandle_t handle, float NewGain,
                                            float NewIntegrationTime,
                                            uint8_t *pNumberOfFramesToSkip,
                                            float *pSetGain, float *pSetIntegrationTime,
                                            float *hdr_ratio)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;

    TRACE(OS02C10_DEBUG, "%s: enter with NewIntegrationTime: %f, NewGain: %f\n",
          __func__, NewIntegrationTime, NewGain);

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if ((pNumberOfFramesToSkip == NULL) || (pSetGain == NULL) || (pSetIntegrationTime == NULL)) {
        TRACE(OS02C10_ERROR, "%s: Invalid parameter (NULL pointer detected)\n", __func__);
        return (RET_NULL_POINTER);
    }

    /* Skip silently when PRE_STREAMOFF has paused 3A; trailing calls are expected. */
    if (!pOS02C10Ctx->Streaming) {
        return RET_SUCCESS;
    }

    if (NewIntegrationTime == 0 || NewGain == 0) {
        TRACE(OS02C10_ERROR, "%s: Invalid parameter (NewIntegrationTime or NewGain is 0)\n", __func__);
        return (RET_WRONG_CONFIG);
    }

    if (pOS02C10Ctx->enableHdr)
        return OS02C10_HdrExposureControl(pOS02C10Ctx, NewGain, NewIntegrationTime,
                                          pNumberOfFramesToSkip, pSetGain,
                                          pSetIntegrationTime, hdr_ratio);

    result = OS02C10_IsiSetIntegrationTimeIss(handle, NewIntegrationTime, pSetIntegrationTime,
                                              pNumberOfFramesToSkip, hdr_ratio);
    CHECK_RESULT_RET(result, "SetIntegrationTime");
    result = OS02C10_IsiSetGainIss(handle, NewGain, pSetGain, hdr_ratio);
    CHECK_RESULT_RET(result, "SetGain");

    return result;
}

static RESULT OS02C10_IsiExposureControlExpandedIss(IsiSensorHandle_t handle, float NewGain,
                                                    float NewIntegrationTime, float NewIris,
                                                    uint8_t *pNumberOfFramesToSkip,
                                                    float *pSetGain, float *pSetIntegrationTime,
                                                    float *pSetIris, float *hdr_ratio)
{
    RESULT result = RET_SUCCESS;

    if (pSetIris) {
        result = OS02C10_IsiSetIrisIss(handle, NewIris);
        CHECK_RESULT_RET(result, "SetIris");
        *pSetIris = NewIris;
    }

    result = OS02C10_IsiExposureControlIss(handle, NewGain, NewIntegrationTime,
                                           pNumberOfFramesToSkip, pSetGain,
                                           pSetIntegrationTime, hdr_ratio);
    CHECK_RESULT_RET(result, "ExposureControl");
    return result;
}

static RESULT OS02C10_IsiGetFpsIss(IsiSensorHandle_t handle, uint32_t *pFps)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pFps == NULL)
        return (RET_NULL_POINTER);

    *pFps = pOS02C10Ctx->CurrFps;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiSetFpsIss(IsiSensorHandle_t handle, uint32_t Fps)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02C10_IsiSetFlickerFpsIss(IsiSensorHandle_t handle, uint32_t flickerMode)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    uint32_t current_vts = 0;
    uint32_t base_vts = 0;
    uint32_t requested_vts = 0;
    uint32_t exp = 0;

    if (!pOS02C10Ctx) {
        return RET_NULL_POINTER;
    }

    TRACE(OS02C10_DEBUG, "%s: set sensor flickerMode = %u\n", __func__, flickerMode);

    if (pOS02C10Ctx->flicker_fps_mode == flickerMode) {
        return RET_SUCCESS;
    }
    if (flickerMode > ISI_AE_ANTIBANDING_MODE_AUTO) {
        TRACE(OS02C10_INFO, "%s: Invalid flickerMode (%u), setting ISI_AE_ANTIBANDING_MODE_AUTO instead.\n",
              __func__, flickerMode);
        flickerMode = ISI_AE_ANTIBANDING_MODE_AUTO;
    }
    pOS02C10Ctx->flicker_fps_mode = flickerMode;

    if (pOS02C10Ctx->enableHdr) {
        /* Frame length only; the short exposure limits do not depend on it */
        result = OS02C10_getNewVtsAntiFlicker(pOS02C10Ctx, pOS02C10Ctx->original_vts, &requested_vts);
        CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
        requested_vts = MAX(MIN(requested_vts, OS02C10_VTS_MAX), pOS02C10Ctx->original_vts);
        if (requested_vts != pOS02C10Ctx->vts) {
            pOS02C10Ctx->vts = requested_vts;
            pOS02C10Ctx->hdr_exp[0] = MIN(pOS02C10Ctx->hdr_exp[0], requested_vts -
                                          OS02C10_HDR_EXPOSURE_MARGIN - pOS02C10Ctx->hdr_exp[1]);
            pOS02C10Ctx->AecCurIntegrationTimeLong =
                pOS02C10Ctx->hdr_exp[0] * pOS02C10Ctx->one_line_exp_time;
            result = OS02C10_WriteHdrGroup(pOS02C10Ctx);
            CHECK_RESULT_RET(result, "WriteHdrGroup");
        }
        TRACE(OS02C10_INFO, "%s: flickerMode %u, vts %u, fps %u\n", __func__,
              flickerMode, requested_vts, pOS02C10Ctx->CurrFps);
        return RET_SUCCESS;
    }

    current_vts = pOS02C10Ctx->vts;

    exp = roundf(pOS02C10Ctx->AecCurIntegrationTime / pOS02C10Ctx->one_line_exp_time);

    base_vts = current_vts;
    if (current_vts > pOS02C10Ctx->original_vts) {
        base_vts = MAX(exp + OS02C10_EXPOSURE_MARGIN, pOS02C10Ctx->original_vts);
        pOS02C10Ctx->unlimit_fps_vts_changed =
            base_vts > pOS02C10Ctx->original_vts && pOS02C10Ctx->unlimit_fps;
    }

    result = OS02C10_getNewVtsAntiFlicker(pOS02C10Ctx, base_vts, &requested_vts);
    CHECK_RESULT_RET(result, "getNewVtsAntiFlicker");
    requested_vts = MAX(MIN(requested_vts, OS02C10_VTS_MAX), pOS02C10Ctx->original_vts);

    if (current_vts != requested_vts) {
        exp = MIN(exp, requested_vts - OS02C10_EXPOSURE_MARGIN);
        TRACE(OS02C10_DEBUG, "%s: vts %u -> %u, exposure %u rows\n", __func__,
              current_vts, requested_vts, exp);
        if (requested_vts < current_vts) {
            result = OS02C10_WriteExposure(pOS02C10Ctx, exp);
            CHECK_RESULT_RET(result, "WriteExposure");
        }
        result = OS02C10_WriteVts(pOS02C10Ctx, requested_vts);
        CHECK_RESULT_RET(result, "WriteVts");
        pOS02C10Ctx->AecCurIntegrationTime = exp * pOS02C10Ctx->one_line_exp_time;
    }

    pOS02C10Ctx->MaxIntegrationLine = requested_vts - OS02C10_EXPOSURE_MARGIN;
    pOS02C10Ctx->AecMaxIntegrationTime =
        pOS02C10Ctx->one_line_exp_time * pOS02C10Ctx->MaxIntegrationLine;

    TRACE(OS02C10_INFO, "%s: flickerMode %u, vts %u, fps %u\n", __func__,
          flickerMode, requested_vts, pOS02C10Ctx->CurrFps);
    return result;
}

static RESULT OS02C10_IsiGetAutoFpsInfoIss(IsiSensorHandle_t handle, IsiAutoFps_t *pAutoFpsInfo)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02C10_IsiGetStartEvIss(IsiSensorHandle_t handle, uint64_t *pStartEv)
{
    RESULT result = RET_SUCCESS;
    return (result);
}

static RESULT OS02C10_IsiGetIspStatusIss(IsiSensorHandle_t handle, IsiIspStatus_t *pIspStatus)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    if (pOS02C10Ctx == NULL || pOS02C10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_WRONG_HANDLE;
    }

    if (pIspStatus == NULL)
        return RET_NULL_POINTER;

    pIspStatus->useSensorAE = false;
    pIspStatus->useSensorBLC = false;
    pIspStatus->useSensorAWB = false;

    return RET_SUCCESS;
}

/* Colour bars on the L, LCG and VS channels, as the kernel driver writes them */
static RESULT OS02C10_IsiSetTpgIss(IsiSensorHandle_t handle, IsiTpg_t Tpg)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    uint32_t value = Tpg.enable ? OS02C10_TEST_PATTERN_ENABLE : 0;

    if (pOS02C10Ctx == NULL || pOS02C10Ctx->IsiCtx.HalHandle == NULL) {
        return RET_NULL_POINTER;
    }

    if (pOS02C10Ctx->Configured != BOOL_TRUE)
        return RET_WRONG_STATE;

    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_TEST_PATTERN_L, 1, value);
    CHECK_RESULT_RET(result, "write test pattern L");
    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_TEST_PATTERN_LCG, 1, value);
    CHECK_RESULT_RET(result, "write test pattern LCG");
    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_TEST_PATTERN_VS, 1, value);
    CHECK_RESULT_RET(result, "write test pattern VS");

    pOS02C10Ctx->TestPattern = Tpg.enable;
    return result;
}

static RESULT OS02C10_IsiGetTpgIss(IsiSensorHandle_t handle, IsiTpg_t *Tpg)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    uint32_t value = 0;

    if (pOS02C10Ctx == NULL || pOS02C10Ctx->IsiCtx.HalHandle == NULL || Tpg == NULL) {
        return RET_NULL_POINTER;
    }

    if (pOS02C10Ctx->Configured != BOOL_TRUE)
        return RET_WRONG_STATE;

    result = OS02C10_IsiReadRegIss(handle, OS02C10_REG_TEST_PATTERN_L, &value);
    CHECK_RESULT_RET(result, "read test pattern");

    Tpg->enable = (value & OS02C10_TEST_PATTERN_ENABLE) ? 1 : 0;
    if (Tpg->enable) {
        Tpg->pattern = value;
    }
    pOS02C10Ctx->TestPattern = Tpg->enable;

    return result;
}

static RESULT OS02C10_IsiFocusCreateIss(IsiSensorHandle_t handle)
{
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiFocusReleaseIss(IsiSensorHandle_t handle)
{
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiFocusGetCalibrateIss(IsiSensorHandle_t handle, IsiFocusCalibAttr_t *pFocusCalib)
{
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiFocusSetIss(IsiSensorHandle_t handle, IsiFocusPos_t *pPos)
{
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiFocusGetIss(IsiSensorHandle_t handle, IsiFocusPos_t *pPos)
{
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiSetAgainDgainIss(IsiSensorHandle_t handle, IsiUserGain_t Gain)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;
    int32_t again, dgain;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    again = (int32_t)roundf(Gain.again * OS02C10_AGAIN_ONE);
    if ((again < OS02C10_AGAIN_ONE) || (again > OS02C10_AGAIN_MAX)) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor again (%f)\n", __func__, Gain.again);
        return (RET_OUTOFRANGE);
    }
    again = OS02C10_AgainStep(again);

    dgain = (int32_t)roundf(Gain.dgain * OS02C10_DGAIN_ONE);
    if ((dgain < OS02C10_DGAIN_ONE) || (dgain > OS02C10_DGAIN_MAX)) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor dgain (%f)\n", __func__, Gain.dgain);
        return (RET_OUTOFRANGE);
    }

    if (pOS02C10Ctx->enableHdr) {
        /* Both exposures */
        for (int i = 0; i < 2; i++) {
            pOS02C10Ctx->hdr_again[i] = again;
            pOS02C10Ctx->hdr_dgain[i] = dgain;
        }
        pOS02C10Ctx->AecCurGain = OS02C10_CtrlsToGain(again, dgain);
        pOS02C10Ctx->AecCurGainLong = pOS02C10Ctx->AecCurGain *
                                      (pOS02C10Ctx->hdr_hcg_lef ? pOS02C10Ctx->hcg_factor : 1.0f);
        return OS02C10_WriteHdrGroup(pOS02C10Ctx);
    }

    result = OS02C10_WriteGain(pOS02C10Ctx, again, dgain);
    CHECK_RESULT_RET(result, "WriteGain");
    pOS02C10Ctx->AecCurGain = OS02C10_CtrlsToGain(again, dgain);

    return result;
}

static RESULT OS02C10_IsiGetIrisIss(IsiSensorHandle_t handle, float *pSetIris)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (pSetIris == NULL)
        return (RET_NULL_POINTER);

    *pSetIris = 1.0;
    return RET_SUCCESS;
}

/* Fixed iris */
RESULT OS02C10_IsiSetIrisIss(IsiSensorHandle_t handle, const float NewIris)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (NewIris < OS02C10_IRIS_MIN_VAL || NewIris > OS02C10_IRIS_MAX_VAL) {
        TRACE(OS02C10_ERROR, "%s: Invalid Iris %f\n", __func__, NewIris);
    }

    return RET_SUCCESS;
}

/* Only hcg_lef applies: in HDR the short exposure stays at low conversion gain */
static RESULT OS02C10_IsiGetHCGIss(IsiSensorHandle_t handle, bool *phcg_lef, bool *phcg_sef1, bool *phcg_sef2)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    if (phcg_lef == NULL || phcg_sef1 == NULL || phcg_sef2 == NULL)
        return (RET_NULL_POINTER);

    *phcg_lef = pOS02C10Ctx->hcg_lef;
    *phcg_sef1 = false;
    *phcg_sef2 = false;
    return RET_SUCCESS;
}

static RESULT OS02C10_IsiSetHCGIss(IsiSensorHandle_t handle, bool hcg_lef, bool hcg_sef1, bool hcg_sef2)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;
    RESULT result = RET_SUCCESS;

    if (pOS02C10Ctx == NULL) {
        TRACE(OS02C10_ERROR, "%s: Invalid sensor handle (NULL pointer detected)\n", __func__);
        return (RET_WRONG_HANDLE);
    }

    pOS02C10Ctx->hcg_lef = hcg_lef;
    if (!pOS02C10Ctx->Streaming)
        return RET_SUCCESS;

    /* HDR: in the group record with the long exposure recomputed for it */
    if (pOS02C10Ctx->enableHdr) {
        float ratio[2] = { pOS02C10Ctx->hdr_ratio, 1.0f };
        float gain, it;
        uint8_t skip;

        if (pOS02C10Ctx->Resync || hcg_lef == pOS02C10Ctx->hdr_hcg_lef)
            return RET_SUCCESS;
        return OS02C10_HdrExposureControl(pOS02C10Ctx, pOS02C10Ctx->AecCurGain,
                                          pOS02C10Ctx->AecCurIntegrationTime, &skip, &gain, &it, ratio);
    }

    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_CONV_GAIN, 1,
                              hcg_lef ? OS02C10_CONV_GAIN_HCG : OS02C10_CONV_GAIN_LCG);
    CHECK_RESULT_RET(result, "write conversion gain");
    result = OS02C10_WriteReg(pOS02C10Ctx, OS02C10_REG_CONV_GAIN_AUX, 1,
                              hcg_lef ? OS02C10_CONV_GAIN_AUX_HCG : OS02C10_CONV_GAIN_AUX_LCG);
    CHECK_RESULT_RET(result, "write conversion gain aux");

    return RET_SUCCESS;
}

/*
 * Long rows the ISP receives before the first short row. The real offset is
 * short exposure + 4 rows; the ISP gets the largest one the mode allows.
 */
static RESULT OS02C10_IsiGetHdrBlankingLinesIss(IsiSensorHandle_t handle, uint32_t *pBlankingLines,
                                                size_t elementCount)
{
    OS02C10_Context_t *pOS02C10Ctx = (OS02C10_Context_t *)handle;

    if (pOS02C10Ctx == NULL || pBlankingLines == NULL)
        return (RET_NULL_POINTER);

    if (elementCount != 2) {
        TRACE(OS02C10_ERROR, "%s: Invalid element count %zu, expected 2\n", __func__, elementCount);
        return RET_OUTOFRANGE;
    }

    pBlankingLines[0] = OS02C10_EXP_SHORT_MAX + OS02C10_STG_DELAY;
    pBlankingLines[1] = 0;
    return RET_SUCCESS;
}

RESULT OS02C10_IsiGetSensorIss(IsiSensor_t *pIsiSensor)
{
    RESULT result = RET_SUCCESS;
    static const char SensorName[16] = "OS02C10";

    if (pIsiSensor != NULL) {
        pIsiSensor->pszName = SensorName;
        pIsiSensor->pIsiCreateIss = OS02C10_IsiCreateIss;
        pIsiSensor->pIsiReleaseIss = OS02C10_IsiReleaseIss;
        pIsiSensor->pIsiGetModeIss = OS02C10_IsiGetModeIss;
        pIsiSensor->pIsiSetModeIss = OS02C10_IsiSetModeIss;
        pIsiSensor->pIsiEnumModeIss = OS02C10_IsiEnumModeIss;
        pIsiSensor->pIsiGetCapsIss = OS02C10_IsiGetCapsIss;
        pIsiSensor->pIsiSetupIss = OS02C10_IsiSetupIss;
        pIsiSensor->pIsiCheckConnectionIss = OS02C10_IsiCheckConnectionIss;
        pIsiSensor->pIsiGetRevisionIss = OS02C10_IsiGetRevisionIss;
        pIsiSensor->pIsiSetStreamingIss = OS02C10_IsiSetStreamingIss;
        pIsiSensor->pIsiReadRegIss = OS02C10_IsiReadRegIss;
        pIsiSensor->pIsiWriteRegIss = OS02C10_IsiWriteRegIss;

        /* AEC functions */
        pIsiSensor->pIsiGetGainLimitsIss = OS02C10_IsiGetGainLimitsIss;
        pIsiSensor->pIsiGetIrisLimitsIss = OS02C10_IsiGetIrisLimitsIss;
        pIsiSensor->pIsiSetIrisLimitsIss = OS02C10_IsiSetIrisLimitsIss;
        pIsiSensor->pIsiGetIntegrationTimeLimitsIss = OS02C10_IsiGetIntegrationTimeLimitsIss;
        pIsiSensor->pIsiGetAbsoluteIntegrationTimeLimitsIss = OS02C10_IsiGetAbsoluteIntegrationTimeLimitsIss;

        pIsiSensor->pIsiExposureControlIss = OS02C10_IsiExposureControlIss;
        pIsiSensor->pIsiExposureControlExpandedIss = OS02C10_IsiExposureControlExpandedIss;
        pIsiSensor->pIsiSetIntegrationTimeIss = OS02C10_IsiSetIntegrationTimeIss;

        /* Linear: one exposure reported as all; HDR: the 3A's exposure is the short one */
        pIsiSensor->pIsiGetLongIntegrationTimeIss = OS02C10_IsiGetLongIntegrationTimeIss;
        pIsiSensor->pIsiGetIntegrationTimeIss = OS02C10_IsiGetIntegrationTimeIss;
        pIsiSensor->pIsiGetShortIntegrationTimeIss = OS02C10_IsiGetIntegrationTimeIss;
        pIsiSensor->pIsiGetVSIntegrationTimeIss = OS02C10_IsiGetIntegrationTimeIss;

        pIsiSensor->pIsiGetLongGainIss = OS02C10_IsiGetLongGainIss;
        pIsiSensor->pIsiGetGainIss = OS02C10_IsiGetGainIss;
        pIsiSensor->pIsiGetShortGainIss = OS02C10_IsiGetGainIss;
        pIsiSensor->pIsiGetVSGainIss = OS02C10_IsiGetGainIss;

        pIsiSensor->pIsiGetGainIncrementIss = OS02C10_IsiGetGainIncrementIss;
        pIsiSensor->pIsiGetIrisIncrementIss = OS02C10_IsiGetIrisIncrementIss;
        pIsiSensor->pIsiGetIntegrationTimeIncrementIss = OS02C10_IsiGetIntegrationTimeIncrementIss;
        pIsiSensor->pIsiSetGainIss = OS02C10_IsiSetGainIss;
        pIsiSensor->pIsiGetFpsIss = OS02C10_IsiGetFpsIss;
        pIsiSensor->pIsiSetFpsIss = OS02C10_IsiSetFpsIss;
        pIsiSensor->pIsiSetFlickerFpsIss = OS02C10_IsiSetFlickerFpsIss;
        pIsiSensor->pIsiUnlimitFpsIss = OS02C10_IsiUnlimitFpsIss;
        pIsiSensor->pIsiLimitFpsIss = OS02C10_IsiLimitFpsIss;
        pIsiSensor->pIsiGetAutoFpsInfoIss = OS02C10_IsiGetAutoFpsInfoIss;
        pIsiSensor->pIsiGetStartEvIss = OS02C10_IsiGetStartEvIss;
        pIsiSensor->pIsiGetIrisIss = OS02C10_IsiGetIrisIss;
        pIsiSensor->pIsiSetIrisIss = OS02C10_IsiSetIrisIss;
        pIsiSensor->pIsiGetHCGIss = OS02C10_IsiGetHCGIss;
        pIsiSensor->pIsiSetHCGIss = OS02C10_IsiSetHCGIss;

        /* SENSOR ISP */
        pIsiSensor->pIsiGetIspStatusIss = OS02C10_IsiGetIspStatusIss;

        /* SENSOR OTHER FUNC */
        pIsiSensor->pIsiSetPowerIss = OS02C10_IsiSetPowerIss;
        pIsiSensor->pIsiSetTpgIss = OS02C10_IsiSetTpgIss;
        pIsiSensor->pIsiGetTpgIss = OS02C10_IsiGetTpgIss;
        pIsiSensor->pIsiGetHdrBlankingLinesIss = OS02C10_IsiGetHdrBlankingLinesIss;

        /* AF */
        pIsiSensor->pIsiFocusCreateIss = OS02C10_IsiFocusCreateIss;
        pIsiSensor->pIsiFocusReleaseIss = OS02C10_IsiFocusReleaseIss;
        pIsiSensor->pIsiFocusGetCalibrateIss = OS02C10_IsiFocusGetCalibrateIss;
        pIsiSensor->pIsiFocusSetIss = OS02C10_IsiFocusSetIss;
        pIsiSensor->pIsiFocusGetIss = OS02C10_IsiFocusGetIss;
        pIsiSensor->pIsiSetAgainDgainIss = OS02C10_IsiSetAgainDgainIss;
    } else {
        result = RET_NULL_POINTER;
    }

    return (result);
}

/*****************************************************************************
 * each sensor driver need declare this struct for isi load
 *****************************************************************************/
IsiCamDrvConfig_t IsiCamDrvConfig = {
    .CameraDriverID = 0x9012,
    .pIsiHalEnumModeIss = OS02C10_IsiHalEnumModeIss,
    .pIsiGetSensorIss = OS02C10_IsiGetSensorIss,
};
