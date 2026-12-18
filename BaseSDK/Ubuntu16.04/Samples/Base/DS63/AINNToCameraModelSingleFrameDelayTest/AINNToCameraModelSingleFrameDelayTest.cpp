/*
The sample code is compatible with the PeopleCounting algorithm package, may not be compatible with other algorithms.
The sample illustrates the two common parameter types encountered when configuring algorithm parameters: numeric type and string type. 
In the example, NUMERICAL_PARAM_TYPE is used to specify the parameter type.
*/
#include <iostream>
#ifdef _WIN32
#include <sys/timeb.h>
#else
#include <time.h>
#endif
#include <thread>
#include <fstream>
#include <string>
#include <cstring> 
#include "Scepter_api.h"
#include "Scepter_ai_api.h"
#include "get_cpu_vmem.h"
using namespace std;
#define NUMERICAL_PARAM_TYPE //Whether use numerical type

uint64_t getCurrentTime()
{
#ifdef _WIN32
    timeb timeInfo;
    ftime(&timeInfo);
    return (timeInfo.time * 1000 + timeInfo.millitm);
#else
    timespec timeInfo;
    clock_gettime(CLOCK_REALTIME, &timeInfo);
    return (timeInfo.tv_sec * 1000 + timeInfo.tv_nsec/1000000);
#endif
} 

int main()
{
	// Must use GUI tool import specific configuration first
	cout << "---AINNToCameraModelSingleFrameDelayTest---" << endl;
	uint32_t deviceCount;
	ScDeviceInfo* pDeviceListInfo = NULL;
	ScDeviceHandle deviceHandle = 0;
	ScAinnModuleHandle ainnModuleHandle = 0;
	ScStatus status = SC_OTHERS;

	//Initialize the ScepterSDK.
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

	//Get the count of devices.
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

	//Get the infomation of devices.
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
	//Open the first device by serial number.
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
	// set soft work model
	status = scSetWorkMode(deviceHandle, SC_SOFTWARE_TRIGGER_MODE);
	if (status != ScStatus::SC_OK)
	{
		cout << "[scSetWorkMode] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	int frameRate = 0;
	status = scGetFrameRate(deviceHandle, &frameRate);
	if (status != ScStatus::SC_OK)
	{
		cout << "[scGetFrameRate] fail, ScStatus(" << status << ")." << endl;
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

	status = scAinnModuleSetEnabled(ainnModuleHandle, false);
	if (status != ScStatus::SC_OK)
	{
		cout << "[scAinnModuleSetEnabled] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}

	//Start the data stream.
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
	//Wait for the device to upload image data
	this_thread::sleep_for(chrono::milliseconds(1000));
	ScFrameReady FrameReady = { 0 };
	ScFrame depthFrame = { 0 };
	ofstream csvWriter;
	string fileName = "";
	csvWriter.open(fileName.append("AINNToCameraModelSingleFrameDelayTest.csv"));
	if (!csvWriter.is_open())
	{
		cout << "csv file open failed" << endl;
		return 1;
	}
	csvWriter << "frameIndex,cpu,mem,TotalDelay,ExcludeDelayofExposure" << endl;
	uint64_t endTimestamp = 0;
	uint64_t startTimestamp = 0;
	uint64_t deviceTimestamp = 0;
	uint64_t frameInterval = 0;
	uint64_t frameIntervalNTP = 0;
	int current_pid = GetCurrentPid();
	float cpu = 0;
	float vmem = 0;
	uint32_t number = 100;
	for (uint32_t i = 0; i < number; i++)
	{
		//call the below api to trigger one frame, then the frame will be sent
		// if do not call this function, the frame will not be sent and the below call will return timeout fail
		status = scSoftwareTriggerOnce(deviceHandle);

		startTimestamp = getCurrentTime();
		if (status != ScStatus::SC_OK)
		{
			cout << "[scSoftwareTriggerOnce] fail, ScStatus(" << status << ")." << endl;
			continue;
		}
		//If no image is ready within 1200ms, the function will return ScRetGetFrameReadyTimeOut
		status = scGetFrameReady(deviceHandle, 1200, &FrameReady);
		if (status != ScStatus::SC_OK)
		{
			cout << "[scGetFrameReady] fail, ScStatus(" << status << ")." << endl;
			continue;
		}
		if (1 == FrameReady.depth)
		{
			status = scGetFrame(deviceHandle, SC_DEPTH_FRAME, &depthFrame);
			if (depthFrame.pFrameData != NULL)
			{
				if (depthFrame.frameIndex % 10 == 0)
				{
					cout << "[scGetFrame] ScStatus(" << status << "). "
						<< "frameType:" << depthFrame.frameType << "  "
						<< "frameIndex:" << depthFrame.frameIndex << endl;
				}

				endTimestamp = getCurrentTime();
				deviceTimestamp = depthFrame.deviceTimestamp;
				frameInterval = endTimestamp - startTimestamp;
				frameIntervalNTP = endTimestamp - deviceTimestamp;
				cpu = GetCpuUsageRatio(current_pid);
				vmem = GetMemoryUsage(current_pid);
				if (frameIntervalNTP > 2000)
				{
					csvWriter << depthFrame.frameIndex << "," << cpu << "," << vmem << "," << frameInterval <<  ",N/A" << endl;
				}
				else
				{
					csvWriter << depthFrame.frameIndex << "," << cpu << "," << vmem << "," << frameInterval << "," << frameIntervalNTP << endl;
				}
			}
		}
		this_thread::sleep_for(chrono::milliseconds(1000 / frameRate));
	}
	csvWriter.close();
	status = scSetWorkMode(deviceHandle, SC_ACTIVE_MODE);
	if (status == ScStatus::SC_OK)
	{
		cout << "[scSetWorkMode] success, ScStatus(" << status << "). Set SC_ACTIVE_MODE." << endl;
	}
	else
	{
		cout << "[scSetWorkMode] fail, ScStatus(" << status << ")." << endl;
		return 1;
	}
	//Close the opened device.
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
