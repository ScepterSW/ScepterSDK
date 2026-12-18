#ifndef SCEPTER_AI_API
#define SCEPTER_AI_API

/**
 * @file Scepter_ai_api.h
 * @brief Scepter AI API header file.
 * Copyright (c) 2026 Goermicro Inc.
 */

/*! \mainpage Scepter AI API Documentation
 *
 * \section intro_sec Introduction
 *
 * Welcome to the Scepter AI API documentation. This documentation enables you to quickly get started in your
 * development efforts to programmatically interact with the Scepter AI.
 */

#include "Scepter_define.h"

typedef enum
{
    AINN_CONTINUOUS_RUN_MODE = 0x00,   //!< Enter the continuous mode.
    AINN_SINGLE_RUN_MODE     = 0x01,   //!< Enter the single run mode, at this time need to invoke scAinnModuleTriggerOnce, to trigger frame once and get the algo result of this frame.
    AINN_SINGLE_REPORT_MODE  = 0x02    //!< Enter the single report mode. at this time need to invoke scAinnModuleTriggerOnce, to trigger an algo result.
} ScAinnModuleMode;

#pragma pack(push, 1)

typedef struct
{
    uint32_t resultIndex;       //!< The index of the AI result.
    uint8_t* pResultData;       //!< A buffer containing the AI result's data.
    uint32_t dataLen;           //!< The length of AI result, in bytes.
    uint64_t resultTimestamp;   //!< The timestamp(in milliseconds) when the AI result be generated on the module AI mode.
} ScAinnResult;

#pragma pack(pop)

SCEPTER_C_API_EXPORT ScStatus scOpenAinnModuleByIP(const char* ip, ScAinnModuleHandle* pModule);

/**
 * @brief        Set the AI module start or stop working.
 * @param[in]    module          The handle of the module on which to set the AI module state.
 * @param[in]    bEnabled        Set to <code>true</code> to start working or <code>false</code> to stop working.
 * @return       ::SC_OK         If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleSetEnabled(ScAinnModuleHandle module, bool bEnabled);

/**
 * @brief        Get the AI module working state.
 * @param[in]    module          The handle of the module on which to get the AI module state.
 * @param[out]   pEnabled        Get to <code>true</code> to is working or <code>false</code> to is not working.
 * @return       ::SC_OK         If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleGetEnabled(ScAinnModuleHandle module, bool* pEnabled);

/**
 * @brief        Set the param for the AI module
 * @param[in]   module          The handle of the module from which to set the param value.
 * @param[in]   pInBuffer       Pointer to the input parameters' buffer.
 * @param[in]   inbufferSize    The size, in bytes, of the parameter value contained in pInBuffer.
 * @param[out]  pOutBuffer      Pointer to the output buffer.
 * @param[out]  pOutBufferSize  Pointer to the output buffer vaild size in bytes.
 * @return       ::SC_OK        If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleSetParam(ScAinnModuleHandle module, void* pInBuffer, uint32_t inbufferSize, void* pOutBuffer, uint32_t* pOutBufferSize);

/**
 * @brief        Get the param for the AI module
 * @param[in]   module          The handle of the module from which to set the param value.
 * @param[in]   pInBuffer       Pointer to the input parameters' buffer.
 * @param[in]   inbufferSize    The size, in bytes, of the parameter value contained in pInBuffer.
 * @param[out]  pOutBuffer      Pointer to the output buffer.
 * @param[out]  pOutBufferSize  Pointer to the output buffer vaild size in bytes.
 * @return       ::SC_OK        If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleGetParam(ScAinnModuleHandle module, void* pInBuffer, uint32_t inbufferSize, void* pOutBuffer, uint32_t* pOutBufferSize);

/**
 * @brief        Set the working mode of the AI module.
 * @param[in]    module      The handle of the module.
 * @param[in]    mode        The mode defined by ::ScAinnModuleMode.
 * @return       ::SC_OK     If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleSetWorkMode(ScAinnModuleHandle module, ScAinnModuleMode mode);

/**
 * @brief        Get the working mode of the AI module.
 * @param[in]    module      The handle of the module.
 * @param[out]   mode        The mode defined by ::ScAinnModuleMode.
 * @return       ::SC_OK     If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleGetWorkMode(ScAinnModuleHandle module, ScAinnModuleMode* mode);

/**
 * @brief        Do trigger once if the AI module is in AI_SINGLE_RUN_MODE.
 * @param[in]    module      The handle of the module.
 * @return       ::SC_OK     If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleTriggerOnce(ScAinnModuleHandle module);

/**
 * @brief        Get the result of the AI mode
 * @param[in]    module       The handle of the AI module.
 * @param[in]    waitTime     The unit is millisecond, the value is in the range (0,65535).
 * @param[out]   pAIResult    Pointer to a buffer in which to store the signal on which AI result is ready to be get.
 * @return       ::SC_OK      If the function succeeded, or one of the error values defined by ::ScStatus.
 */
SCEPTER_C_API_EXPORT ScStatus scAinnModuleGetResult(ScAinnModuleHandle module, uint16_t waitTime, ScAinnResult* pAIResult);

/**
 * @brief        Close AI mode
 * @param[in]    module       The handle of the AI module.
 * @param[in]    pfilekPath   Pointer to a buffer containing the AI mode file path.
 * @return       ::SC_OK      If the function succeeded, or one of the error values defined by ::ScStatus.
 */

SCEPTER_C_API_EXPORT ScStatus scCloseAinnModule(ScAinnModuleHandle* pModule);
#endif /* SCEPTER_AI_API */
