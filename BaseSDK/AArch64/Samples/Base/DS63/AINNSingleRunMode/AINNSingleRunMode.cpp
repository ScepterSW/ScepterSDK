/*
The sample code is compatible with the PeopleCounting algorithm package, may not be compatible with other algorithms.
The sample illustrates the two common parameter types encountered when configuring algorithm parameters: numeric type and string type. 
In the example, NUMERICAL_PARAM_TYPE is used to specify the parameter type.
*/
#include <thread>
#include <iostream>
#include <iomanip>
#include <cstring>
#include "Scepter_api.h"
#include "Scepter_ai_api.h"
#define NUMERICAL_PARAM_TYPE //Whether use numerical type
#define ResultCount 10
using namespace std;

ScStatus SetParams(ScAinnModuleHandle ainnModuleHandle)
{
	ScStatus status = SC_OTHERS;

	status = scAinnModuleSetWorkMode(ainnModuleHandle, AINN_SINGLE_RUN_MODE);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scAinnModuleSetWorkMode] success, ScStatus(" << status << "). Set AINN_SINGLE_RUN_MODE." << endl;
	}
	else
	{
		cout << "[scAinnModuleSetWorkMode] fail, ScStatus(" << status << ")." << endl;
		return status;
	}

	status = scAinnModuleSetEnabled(ainnModuleHandle, true);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scAinnModuleSetEnabled] success, ScStatus(" << status << "). Enable AINN module." << endl;
	}
	else
	{
		cout << "[scAinnModuleSetEnabled] fail, ScStatus(" << status << ")." << endl;
		return status;
	}

	return SC_OK;
}

int main()
{
	cout << "---AINNSingleRunMode---" << endl;

	uint32_t deviceCount;
	ScDeviceInfo* pDeviceListInfo = NULL;
	ScDeviceHandle deviceHandle = 0;
	ScAinnModuleHandle ainnModuleHandle = 0;
	ScStatus status = SC_OTHERS;

	status = scInitialize();
	if (status == ScStatus::SC_OK)
	{
		cout << "[scInitialize] success, ScStatus(" << status << ")." << endl;
	}
	else
	{
		cout << "[scInitialize] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	status = scGetDeviceCount(&deviceCount, 3000);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scGetDeviceCount] success, ScStatus(" << status << "). The device count is " << deviceCount << endl;
	}
	else
	{
		cout << "[scGetDeviceCount] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	if (0 == deviceCount)
	{
		cout << "[scGetDeviceCount] scans for 3000ms and then returns the device count is 0. Make sure the device is on the network before running the samples." << endl;
		return 1;
	}

	pDeviceListInfo = new ScDeviceInfo[deviceCount];
	status = scGetDeviceInfoList(deviceCount, pDeviceListInfo);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scGetDeviceInfoList] success, ScStatus(" << status << ").";
		if (SC_CONNECTABLE != pDeviceListInfo[0].status)
		{
			cout << " The first device [status]: " << pDeviceListInfo[0].status << " does not support connection." << endl;
			delete[] pDeviceListInfo;
			pDeviceListInfo = NULL;
			return 1;
		}
	}
	else
	{
		cout << "[scGetDeviceInfoList] fail, ScStatus(" << status << ")." << endl;
		delete[] pDeviceListInfo;
		pDeviceListInfo = NULL;
		return 1;
	}

	cout << " The first deviceInfo, <serialNumber>: " << pDeviceListInfo[0].serialNumber
		<< ", <ip>: " << pDeviceListInfo[0].ip << ", <status>: " << pDeviceListInfo[0].status << endl;

	status = scOpenDeviceBySN(pDeviceListInfo[0].serialNumber, &deviceHandle);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scOpenDeviceBySN] success, ScStatus(" << status << ")." << endl;
	}
	else
	{
		cout << "[scOpenDeviceBySN] fail, ScStatus(" << status << ")." << endl;
		delete[] pDeviceListInfo;
		pDeviceListInfo = NULL;
		return 1;
	}
	status = scOpenAinnModuleByIP(pDeviceListInfo[0].ip, &ainnModuleHandle);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scOpenAinnModuleByIP] success, ScStatus(" << status << ")." << endl;
		delete[] pDeviceListInfo;
		pDeviceListInfo = NULL;
	}
	else
	{
		cout << "[scOpenAinnModuleByIP] fail, ScStatus(" << status << ")." << endl;
		delete[] pDeviceListInfo;
		pDeviceListInfo = NULL;
		return 1;
	}

	// Get algo version
#ifdef NUMERICAL_PARAM_TYPE
	uint32_t inputBufVer = 0;
	uint32_t inputBufVerLen = sizeof(inputBufVer);
	void* pInputBuf = (void*)(&inputBufVer);
#else
	char inputBufVer[20] = "0";
	uint32_t inputBufVerLen = (uint32_t)strlen(inputBufVer) + 1;
	void* pInputBuf = (void*)(inputBufVer);
#endif
	char outBufVer[100] = { 0 };
	uint32_t outBufVerLen = sizeof(outBufVer) / sizeof(char);
	status = scAinnModuleGetParam(ainnModuleHandle, pInputBuf, inputBufVerLen, outBufVer, &outBufVerLen);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scAinnModuleGetParam] success, ScStatus(" << status << "). The algo's version is: " << (char*)outBufVer << endl;
	}
	else
	{
		cout << "[scAinnModuleGetParam] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	// Get algo name
#ifdef NUMERICAL_PARAM_TYPE
	uint32_t inputBufName = 1;
	uint32_t inputBufNameLen = sizeof(inputBufName);
	pInputBuf = (void*)(&inputBufName);
#else
	char inputBufName[20] = "1";
	uint32_t inputBufNameLen = (uint32_t)strlen(inputBufName) + 1;
	pInputBuf = (void*)(inputBufName);
#endif
	char outBufName[100] = { 0 };
	uint32_t outBufNameLen = sizeof(outBufName) / sizeof(char);
	status = scAinnModuleGetParam(ainnModuleHandle, pInputBuf, inputBufNameLen, outBufName, &outBufNameLen);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scAinnModuleGetParam] success, ScStatus(" << status << "). The algo's name is: " << (char*)outBufName << endl;
	}
	else
	{
		cout << "[scAinnModuleGetParam] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	int frameRate = 5;
	status = scGetFrameRate(deviceHandle, &frameRate);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scGetFrameRate] success, ScStatus(" << status << "). The device frame rate is " << frameRate << endl;
	}
	else
	{
		cout << "[scGetFrameRate] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	//Set bSetParams to false. if the params has been initialized by "Parameter initialization file" in ScepterGUITool or by SDK API in "DeviceImportParamInitFile" sample.
	bool bSetParams = true;
	if (bSetParams)
	{
		status = SetParams(ainnModuleHandle);
		if (status == ScStatus::SC_OK)
		{
			cout << "[SetParams] success, ScStatus(" << status << ")." << endl;
		}
		else
		{
			cout << "[SetParams] fail, ScStatus(" << status << ")." << endl;
			return 1;
		}
	}

	status = scStartStream(deviceHandle);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scStartStream] success, ScStatus(" << status << ")." << endl;
	}
	else
	{
		cout << "[scStartStream] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	
	ScAinnResult aiResult = { 0 };
	// Clear up expired data 
	uint16_t expiredDataNum = 5; // change it's value as necessary
	for (int index = 0; index < expiredDataNum; index++)
	{
		status = scAinnModuleGetResult(ainnModuleHandle, 50, &aiResult);
		if (status == SC_GET_AI_RESULT_TIME_OUT)
		{
			cout << "Clear up expired data done." << endl;
			aiResult = { 0 };
			break;
		}
	}
	for (int j = 0; j < ResultCount; j++)
	{
		//Call the below api to trigger one result, then the result will be sent.
		// If do not call this function, the result will not be sent and the API of scAIModuleGetResult will return timeout fail.
		status = scAinnModuleTriggerOnce(ainnModuleHandle);
		if (status == ScStatus::SC_OK)
		{
			cout << "[scAinnModuleTriggerOnce] success, ScStatus(" << status << ")." << endl;
		}
		else
		{
			cout << "[scAinnModuleTriggerOnce] fail, ScStatus(" << status << ")." << endl;
			continue;
		}

		ScAinnResult aiResult = { 0 };
		status = scAinnModuleGetResult(ainnModuleHandle, 1200, &aiResult);
		if (status == ScStatus::SC_OK)
		{
			cout << "[scAinnModuleGetResult] success, ScStatus(" << status << "). ScAinnResult <resultIndex>:" << aiResult.resultIndex << " <resultData> "<< aiResult.pResultData << endl;
		}
		else
		{
			cout << "[scAinnModuleGetResult] fail, ScStatus(" << status << ")." << endl;
			continue;
		}
		this_thread::sleep_for(chrono::milliseconds(1200 / frameRate));
	}

	status = scCloseAinnModule(&ainnModuleHandle);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scCloseAinnModule] success, ScStatus(" << status << ")." << endl;
	}
	else
	{
		cout << "[scCloseAinnModule] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	status = scCloseDevice(&deviceHandle);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scCloseDevice] success, ScStatus(" << status << ")." << endl;
	}
	else
	{
		cout << "[scCloseDevice] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	status = scShutdown();
	if (status == ScStatus::SC_OK)
	{
		cout << "[scShutdown] success, ScStatus(" << status << ")." << endl;
	}
	else
	{
		cout << "[scShutdown] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	cout << "---end---" << endl;

	return 0;
}
