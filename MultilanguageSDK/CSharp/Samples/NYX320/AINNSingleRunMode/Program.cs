/*
The sample code is compatible with the PeopleCounting algorithm package, may not be compatible with other algorithms.
The sample illustrates the two common parameter types encountered when configuring algorithm parameters: numeric type and string type. 
In the example, NUMERICAL_PARAM_TYPE is used to specify the parameter type.
*/
#define NUMERICAL_PARAM_TYPE //Whether use numerical type
using System;
using System.Threading;
using Scepter_enums;
using Scepter_types;
using Scepter_api;
using Scepter_ai_enums;
using Scepter_ai_types;
using Scepter_ai_api;
using System.Runtime.InteropServices;
using System.Text;

namespace AINNSingleRunMode
{
    using ScDeviceHandle = System.IntPtr;
    using ScAinnModuleHandle = System.IntPtr;
    class Program
    {
        static int Main(string[] args)
        {
            Console.WriteLine("---AINNSingleRunMode---");

            ScepterAPI VNAPI = new ScepterAPI();
            Scepter_AI_API VN_AI_API = new Scepter_AI_API();
            UInt32 deviceCount = 0;
            ScDeviceHandle deviceHandle = new IntPtr();
            ScAinnModuleHandle ainnModuleHandle = new IntPtr();
            ScStatus status = ScStatus.SC_OTHERS;

            //Initialize the ScepterSDK.
            status = VNAPI.VN_Initialize();
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_Initialize] success ScStatus:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_Initialize] fail ScStatus:(" + status + ").");
                Console.ReadKey(true);
                return 1;
            }

            //Get the count of devices.
            status = VNAPI.VN_GetDeviceCount(ref deviceCount, 3000);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_GetDeviceCount] success ScStatus:(" + status + "). The device count is " + deviceCount);
            }
            else
            {
                Console.WriteLine("[VN_GetDeviceCount] fail ScStatus:(" + status + ").");
                Console.ReadKey(true);
                return 1;
            }
            if (0 == deviceCount)
            {
                Console.WriteLine("[VN_GetDeviceCount] scans for 3000ms and then returns the device count is 0. Make sure the device is on the network before running the samples.");
                Console.ReadKey(true);
                return 1;
            }

            ScDeviceInfo[] pDeviceListInfo = new ScDeviceInfo[deviceCount];
            status = VNAPI.VN_GetDeviceInfoList(deviceCount, pDeviceListInfo);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_GetDeviceInfoList] success status:(" + status + ")." + "The first deviceInfo, <serialNumber>:" + pDeviceListInfo[0].serialNumber + ", <ip>:" + pDeviceListInfo[0].ip + ", <status>:" + pDeviceListInfo[0].status);
                if (ScConnectStatus.SC_CONNECTABLE != pDeviceListInfo[0].status)
                {
                    Console.WriteLine("connect status" + pDeviceListInfo[0].status + "The device state does not support connection.");
                    return 1;
                }
            }
            else
            {
                Console.WriteLine("[VN_GetDeviceInfoList] fail status:" + status);
                return 1;
            }

            status = VNAPI.VN_OpenDeviceBySN(pDeviceListInfo[0].serialNumber, ref deviceHandle);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_OpenDeviceBySN] success status:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_OpenDeviceBySN] fail status:(" + status + ").");
                return 1;
            }
            status = VN_AI_API.VN_OpenAinnModuleByIP(pDeviceListInfo[0].ip, ref ainnModuleHandle);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_OpenAinnModuleByIP] success status:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_OpenAinnModuleByIP] fail status:(" + status + ").");
                return 1;
            }

#if NUMERICAL_PARAM_TYPE
            uint inputValue = 0;
            byte[] inputBytes = BitConverter.GetBytes(inputValue);
#else
            string inputString = "0";
            byte[] inputBytes = Encoding.Default.GetBytes(inputString);
#endif
            uint inbufferSize = (uint)inputBytes.Length;
            IntPtr pInputBuffer = Marshal.AllocHGlobal(inputBytes.Length);
            Marshal.Copy(inputBytes, 0, pInputBuffer, inputBytes.Length);
            UInt32 OutBufferSize = 100;
            IntPtr pOutputBuffer = Marshal.AllocHGlobal((int)OutBufferSize);
            status = VN_AI_API.VN_AinnModuleGetParam(ainnModuleHandle, pInputBuffer, inbufferSize, pOutputBuffer, ref OutBufferSize);
            if (status == ScStatus.SC_OK)
            {
                string strRes = Marshal.PtrToStringAnsi(pOutputBuffer, (int)OutBufferSize);
                Console.WriteLine("[VN_AinnModuleGetParam] success status:(" + status + "). The algo's version is: " + strRes);
            }
            else
            {
                Console.WriteLine("[VN_AinnModuleGetParam] fail status:(" + status + ").");
                Marshal.FreeHGlobal(pInputBuffer);
                Marshal.FreeHGlobal(pOutputBuffer);
                return 1;
            }

#if NUMERICAL_PARAM_TYPE
            inputValue = 1;
            inputBytes = BitConverter.GetBytes(inputValue);
#else
            inputString = "1";
            inputBytes = Encoding.Default.GetBytes(inputString);
#endif
            inbufferSize = (uint)inputBytes.Length;
            Marshal.Copy(inputBytes, 0, pInputBuffer, inputBytes.Length);

            OutBufferSize = 100;
            status = VN_AI_API.VN_AinnModuleGetParam(ainnModuleHandle, pInputBuffer, inbufferSize, pOutputBuffer, ref OutBufferSize);
            if (status == ScStatus.SC_OK)
            {
                string strRes = Marshal.PtrToStringAnsi(pOutputBuffer, (int)OutBufferSize);
                Console.WriteLine("[VN_AinnModuleGetParam] success status:(" + status + "). The algo's name is: " + strRes);
            }
            else
            {
                Console.WriteLine("[VN_AinnModuleGetParam] fail status:(" + status + ").");
                Marshal.FreeHGlobal(pInputBuffer);
                Marshal.FreeHGlobal(pOutputBuffer);
                return 1;
            }
            Marshal.FreeHGlobal(pInputBuffer);
            Marshal.FreeHGlobal(pOutputBuffer);
            // get frameRate
            int frameRate = 0;
            status = VNAPI.VN_GetFrameRate(deviceHandle, ref frameRate);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_GetFrameRate] success status:(" + status + "). Get frameRate " + frameRate);
            }
            else
            {
                Console.WriteLine("[VN_GetFrameRate] fail status:(" + status + ").");
                return 1;
            }
            //Set bSetParams to false. if the params has been initialized by "Parameter initialization file" in ScepterGUITool or by SDK API in "xxxx" sample.
            bool bSetParams = true;
            if (bSetParams)
            {
                status = SetParams(ainnModuleHandle, ref VN_AI_API);
                if (status == ScStatus.SC_OK)
                {
                    Console.WriteLine("[SetParams] success status:(" + status + ").");
                }
                else
                {
                    Console.WriteLine("[SetParams] fail status:(" + status + ").");
                    return 1;
                }
            }
            //Start the data stream.
            status = VNAPI.VN_StartStream(deviceHandle);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_StartStream] success status:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_StartStream] fail status:(" + status + ").");
                return 1;
            }
            ScAinnResult aiResult = new ScAinnResult();
            // Clear up expired data 
            UInt16 expiredDataNum = 5; // change it's value as necessary
            for (int ind = 0; ind < expiredDataNum; ind++)
            {
                status = VN_AI_API.VN_AinnModuleGetResult(ainnModuleHandle, 50, ref aiResult);
                if((int)status == -112)
                {
                    Console.WriteLine("Clear up expired data done.");
                    break;
                }
            }
            //Get the result form AI module.
            for (int j = 0; j < 10; j++)
            {
                //Call the below api to trigger one result, then the result will be sent.
                // If do not call this function, the result will not be sent and the API of scAIModuleGetResult will return timeout fail.
                status = VN_AI_API.VN_AinnModuleTriggerOnce(ainnModuleHandle);
                if (status == ScStatus.SC_OK)
                {
                    Console.WriteLine("[VN_AinnModuleTriggerOnce] success status:(" + status + ").");
                }
                else
                {
                    Console.WriteLine("[VN_AinnModuleTriggerOnce] fail status:(" + status + ").");
                    continue;
                }

                status = VN_AI_API.VN_AinnModuleGetResult(ainnModuleHandle, 1200, ref aiResult);
                if (status == ScStatus.SC_OK)
                {
                    Console.WriteLine("[VN_AinnModuleGetResult] success status:(" + status + "). ScAinnResult <resultIndex>: " + aiResult.resultIndex + " <resultData>: " + Marshal.PtrToStringAnsi(aiResult.pResultData, (int)aiResult.dataLen));
                }
                else
                {
                    Console.WriteLine("[VN_AinnModuleGetResult] fail status:(" + status + ").");
                    continue;
                }
                Thread.Sleep(1200 / frameRate);
            }

            //Stop the started stream.
            status = VNAPI.VN_StopStream(deviceHandle);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_StopStream] success status:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_StopStream] fail status:(" + status + ").");
                return 1;
            }
            status = VN_AI_API.VN_CloseainnModule(ref ainnModuleHandle);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_CloseainnModule] success status:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_CloseainnModule] fail status:(" + status + ").");
                return 1;
            }
            status = VNAPI.VN_CloseDevice(ref deviceHandle);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_CloseDevice] success status:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_CloseDevice] fail status:(" + status + ").");
                return 1;
            }
            status = VNAPI.VN_Shutdown();
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_Shutdown] success status:(" + status + ").");
            }
            else
            {
                Console.WriteLine("[VN_Shutdown] fail status:(" + status + ").");
                return 1;
            }
            Console.WriteLine("---End---");

            return 0;
        }

        public static ScStatus SetParams(ScAinnModuleHandle moduleHandle, ref Scepter_AI_API VN_AI_API)
        {
            ScStatus status = ScStatus.SC_OTHERS;
            //Set AI module continuous running.
            status = VN_AI_API.VN_AinnModuleSetWorkMode(moduleHandle, ScAinnModuleMode.AINN_SINGLE_RUN_MODE);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_AinnModuleSetWorkMode] success status:(" + status + "). Set AINN_SINGLE_RUN_MODE.");
            }
            else
            {
                Console.WriteLine("[VN_AinnModuleSetWorkMode] fail status:(" + status + ").");
                return status;
            }


            //Enable AI module.
            status = VN_AI_API.VN_AinnModuleSetEnabled(moduleHandle, 1);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_AinnModuleSetEnabled] success status:(" + status + "). Enable AI module.");
            }
            else
            {
                Console.WriteLine("[VN_AinnModuleSetEnabled] fail status:(" + status + ").");
                return status;
            }

            return ScStatus.SC_OK;
        }
    }
}
