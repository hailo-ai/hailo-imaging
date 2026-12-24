/******************************************************************************\
|* Copyright (c) 2026 Hailo Technologies Ltd. (Hailo) All rights reserved.    *|
|*                                                                            *|
|* This proprietary software is the confidential and proprietary information  *|
|* of Hailo Technologies Ltd. and licensed to Hailo by VeriSilicon Holdings   *|
|* Co., Ltd. You may not disclose, copy, distribute, any part of this         *|
|* software without the express written permission of Hailo.                  *|
|* You may use this software only in accordance with the terms of the license *|
|* agreement provided with the software ("End User License Agreement").       *|
|*                                                                            *|
\******************************************************************************/
/******************************************************************************\
|* Copyright (c) 2020 by VeriSilicon Holdings Co., Ltd. ("VeriSilicon")       *|
|* All Rights Reserved.                                                       *|
|*                                                                            *|
|* The material in this file is confidential and contains trade secrets of    *|
|* of VeriSilicon.  This is proprietary information owned or licensed by      *|
|* VeriSilicon.  No part of this work may be disclosed, reproduced, copied,   *|
|* transmitted, or used in any way for any purpose, without the express       *|
|* written permission of VeriSilicon.                                         *|
|*                                                                            *|
\******************************************************************************/
/**
 * @file OS02H10_OX02D10_priv.h
 *
 * @brief Interface description for image sensor specific implementation (iss).
 *
 *****************************************************************************/
/**
 * @defgroup OS02H10_priv
 * @{
 *
 */
#ifndef __OS02H10_PRIV_H__
#define __OS02H10_PRIV_H__

#include <ebase/types.h>
#include <common/return_codes.h>
#include <hal/hal_api.h>
#include <isi/isi_common.h>
#include "vvsensor.h"

#include "log.h"
#define LOGTAG "HAILO_OS02H10"
enum
{
    OS02H10_INFO = 0,
    OS02H10_WARN = 1,
    OS02H10_ERROR = 2,
    OS02H10_DEBUG = 3,
};
#undef CREATE_TRACER
#define CREATE_TRACER(name, arg_prefix, arg_level, arg_enabled)

#undef TRACE
#define TRACE(level,...) \
if(level == OS02H10_DEBUG) ALOGD(__VA_ARGS__); \
if(level == OS02H10_INFO) ALOGI(__VA_ARGS__); \
if(level == OS02H10_WARN) ALOGW(__VA_ARGS__); \
if(level == OS02H10_ERROR) ALOGE(__VA_ARGS__);

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct OS02H10_Context_s
{
    IsiSensorContext_t  IsiCtx;                 /**< common context of ISI and ISI driver layer; @note: MUST BE FIRST IN DRIVER CONTEXT */

    struct vvsensor_mode_s SensorMode;

    uint32_t            MaxFps;
    uint32_t            CurrFps;

    IsiCaps_t           CapsConfig;             /**< sensor configuration */
    bool_t              Configured;             /**< flags that config was applied to sensor */
    bool_t              Streaming;              /**< flags that sensor is streaming data */
    bool_t              TestPattern;            /**< flags that sensor is streaming test-pattern */

    float               one_line_exp_time;
    uint32_t            MaxIntegrationLine;
    uint32_t            MinIntegrationLine;
    uint32_t            gain_accuracy;

    uint32_t            vts;                    /**< frame length set by the ISS */
    uint32_t            exp;                    /**< exposure in rows set by the ISS, HDR: long */
    int32_t             again;                  /**< analogue gain code set by the ISS, HDR: long */
    int32_t             dgain;                  /**< digital gain code set by the ISS, HDR: long */
    uint32_t            exp_short;              /**< HDR short exposure in rows */
    int32_t             again_short;            /**< HDR short analogue gain code */
    int32_t             dgain_short;            /**< HDR short digital gain code */
    bool                hcg;                    /**< high conversion gain set by the ISS, HDR: long */
    bool_t              Resync;                 /**< no exposure update yet since stream start */
    uint32_t            original_vts;
    int                 unlimit_fps;
    int                 unlimit_fps_vts_changed;
    IsiSensorAntibandingMode_t flicker_fps_mode;

    float               AecMinGain;
    float               AecMaxGain;

    float               AecMinIris;
    float               AecMaxIris;

    float               AecMinIntegrationTime;
    float               AecMaxIntegrationTime;

    float               AecIntegrationTimeIncrement; /**< _smallest_ increment the sensor/driver can handle (e.g. used for sliders in the application) */
    float               AecGainIncrement;            /**< _smallest_ increment the sensor/driver can handle (e.g. used for sliders in the application) */

    float               AecCurGain;             /**< HDR: short exposure */
    float               AecCurIntegrationTime;  /**< HDR: short exposure */

    bool_t              enableHdr;
    float               AecCurGainLong;         /**< HDR only, x HCG factor with long HCG */
    float               AecCurIntegrationTimeLong; /**< HDR only */
    float               hdr_ratio;              /**< last requested long/short ratio */
    bool                hdr_hcg;                /**< HDR: hcg last written */

    int                 i2c_fd;
    uint32_t            i2c_addr;
    int                 subdev;                 /**< sensor sub-device: HDR frame length */
    uint32_t            vts_kernel;             /**< HDR: frame length in the kernel, 0 unknown */
} OS02H10_Context_t;

static RESULT OS02H10_IsiCreateIss(IsiSensorInstanceConfig_t *pConfig);
static RESULT OS02H10_IsiReleaseIss(IsiSensorHandle_t handle);
static RESULT OS02H10_IsiGetCapsIss(IsiSensorHandle_t handle, IsiCaps_t *pCaps);
static RESULT OS02H10_IsiSetupIss(IsiSensorHandle_t handle, const IsiCaps_t *pCaps);
static RESULT OS02H10_IsiGetHdrBlankingLinesIss(IsiSensorHandle_t handle, uint32_t *pBlankingLines,
                                                size_t elementCount);
static RESULT OS02H10_IsiSetStreamingIss(IsiSensorHandle_t handle, bool_t on);
static RESULT OS02H10_IsiSetPowerIss(IsiSensorHandle_t handle, bool_t on);
static RESULT OS02H10_IsiGetRevisionIss(IsiSensorHandle_t handle, uint32_t *pValue);
static RESULT OS02H10_IsiGetGainLimitsIss(IsiSensorHandle_t handle, float *pMinGain, float *pMaxGain);
static RESULT OS02H10_IsiGetIrisLimitsIss(IsiSensorHandle_t handle, float *pMinIris, float *pMaxIris);
static RESULT OS02H10_IsiSetIrisLimitsIss(IsiSensorHandle_t handle, float minIris, float maxIris);
static RESULT OS02H10_IsiGetIntegrationTimeLimitsIss(IsiSensorHandle_t handle,
                                float *pMinIntegrationTime,
                                float *pMaxIntegrationTime);
static RESULT OS02H10_IsiExposureControlIss(IsiSensorHandle_t handle,
                                float NewGain,
                                float NewIntegrationTime,
                                uint8_t *pNumberOfFramesToSkip,
                                float *pSetGain,
                                float *pSetIntegrationTime,
                                float *hdr_ratio);
static RESULT OS02H10_IsiExposureControlExpandedIss(IsiSensorHandle_t handle,
                                float NewGain,
                                float NewIntegrationTime,
                                float NewIris,
                                uint8_t *pNumberOfFramesToSkip,
                                float *pSetGain,
                                float *pSetIntegrationTime,
                                float *pSetNewIris,
                                float *hdr_ratio);
static RESULT OS02H10_IsiGetGainIss(IsiSensorHandle_t handle, float *pSetGain);
static RESULT OS02H10_IsiGetGainIncrementIss(IsiSensorHandle_t handle, float *pIncr);
static RESULT OS02H10_IsiSetGainIss(IsiSensorHandle_t handle,
                                float NewGain,
                                float *pSetGain,
                                float *hdr_ratio);
static RESULT OS02H10_IsiGetIntegrationTimeIss(IsiSensorHandle_t handle, float *pSetIntegrationTime);
static RESULT OS02H10_IsiGetIntegrationTimeIncrementIss(IsiSensorHandle_t handle, float *pIncr);
static RESULT OS02H10_IsiSetIntegrationTimeIss(IsiSensorHandle_t handle,
                                float NewIntegrationTime,
                                float *pSetIntegrationTime,
                                uint8_t *pNumberOfFramesToSkip,
                                float *hdr_ratio);
static RESULT OS02H10_IsiUnlimitFpsIss(IsiSensorHandle_t handle, float maxIntegrationTime);
static RESULT OS02H10_IsiLimitFpsIss(IsiSensorHandle_t handle);
static RESULT OS02H10_IsiSetFlickerFpsIss(IsiSensorHandle_t handle, uint32_t flickerMode);
static RESULT OS02H10_IsiSetHCGIss(IsiSensorHandle_t handle, bool hcg_lef, bool hcg_sef1, bool hcg_sef2);
static RESULT OS02H10_IsiGetHCGIss(IsiSensorHandle_t handle, bool *phcg_lef, bool *phcg_sef1, bool *phcg_sef2);

#ifdef __cplusplus
}
#endif

/* @} OS02H10_priv */

#endif    /* __OS02H10_PRIV_H__ */
