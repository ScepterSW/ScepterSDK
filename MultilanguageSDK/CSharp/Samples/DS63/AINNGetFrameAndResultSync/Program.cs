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
using System.Collections.Generic;
using System.Text;

namespace AINNGetFrameAndResultSync
{
    using ScDeviceHandle = System.IntPtr;
    using ScAinnModuleHandle = System.IntPtr;
    class Program
    {
        private static Mutex frameMutex = new Mutex();
        private static Mutex resultMutex = new Mutex();
        private static Queue<ScFrame> frameQueue = new Queue<ScFrame>();
        private static Queue<ScAinnResult> resultQueue = new Queue<ScAinnResult>();

        static int Main(string[] args)
        {
            Console.WriteLine("---AINNGetFrameAndResultSync---");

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
            
            //Create two threads to get the frame and the result of AI mode respectively.
            DealThread[] cDealThread = new DealThread[2];
            //Get frame.
            cDealThread[0] = new DealThread(deviceHandle, ainnModuleHandle, 1, true, ref VNAPI, ref VN_AI_API, frameQueue, resultQueue, frameMutex, resultMutex);
            //Get result of AI mode.
            cDealThread[1] = new DealThread(deviceHandle, ainnModuleHandle, 2, true, ref VNAPI, ref VN_AI_API, frameQueue, resultQueue, frameMutex, resultMutex);
            Thread[] t = new Thread[2];
            for (UInt32 i = 0; i < 2; i++)
            {
                t[i] = new Thread(cDealThread[i].Deal);
                t[i].Start();
            }

            //sync.
            ScFrame tFrame = new ScFrame();
            ScAinnResult tAIResult = new ScAinnResult();
            int syncCount = 100;
            while (syncCount > 0)
            {
                {
                    resultMutex.WaitOne();
                    frameMutex.WaitOne();
                    while (0 != resultQueue.Count && 0 != frameQueue.Count)
                    {
                        tAIResult = resultQueue.Peek();
                        tFrame = frameQueue.Peek();

                        if (tFrame.deviceTimestamp == tAIResult.resultTimestamp)
                        {
                            Console.WriteLine("Sync frame index:" + tFrame.frameIndex + ", result index: " + tAIResult.resultIndex + ", timestamp: " + tAIResult.resultTimestamp + ", resultData: " + Marshal.PtrToStringAnsi(tAIResult.pResultData, (int)tAIResult.dataLen));
                            frameQueue.Dequeue();
                            resultQueue.Dequeue();
                            syncCount--;
                            break;
                        }
                        else if (tFrame.deviceTimestamp > tAIResult.resultTimestamp)
                        {
                            Console.WriteLine("Sync result not match bigger, resultIndex: " + tAIResult.resultIndex + ", timestamp: " + tAIResult.resultTimestamp + ", frameIndex:" + tFrame.frameIndex + ", timestamp: " + tFrame.deviceTimestamp);
                            resultQueue.Dequeue();
                        }
                        else if (tFrame.deviceTimestamp < tAIResult.resultTimestamp)
                        {
                            Console.WriteLine("Sync frame not match less, frameIndex:" + tFrame.frameIndex + ", timestamp: " + tFrame.deviceTimestamp + ", resultIndex: " + tAIResult.resultIndex + ", timestamp : " + tAIResult.resultTimestamp);
                            frameQueue.Dequeue();
                        }
                    }
                    resultMutex.ReleaseMutex();
                    frameMutex.ReleaseMutex();
                }
                Thread.Sleep(10);
            }
            
            //Wait for threads done.
            for (UInt32 i = 0; i < 2; i++)
            {
                cDealThread[i].SetRunning(false);
                cDealThread[i].WaitForTestDone();
                t[i].Abort();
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
            status = VN_AI_API.VN_AinnModuleSetWorkMode(moduleHandle, ScAinnModuleMode.AINN_CONTINUOUS_RUN_MODE);
            if (status == ScStatus.SC_OK)
            {
                Console.WriteLine("[VN_AinnModuleSetWorkMode] success status:(" + status + "). Set AINN_CONTINUOUS_RUN_MODE.");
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
    
    class DealThread
    {
        public DealThread(ScDeviceHandle device, ScAinnModuleHandle ainnModule, Int32 type, bool running, ref ScepterAPI pVNAPI, ref Scepter_AI_API pVN_AI_API, Queue<ScFrame> frameQueue, Queue<ScAinnResult> resultQueue, Mutex frameMutex, Mutex resultMutex)
        {
            device_ = device;
            ainnModule_ = ainnModule;
            type_ = type;
            running_ = running;
            VNAPI = pVNAPI;
            VN_AI_API = pVN_AI_API;
            frameQueue_ = frameQueue;
            resultQueue_ = resultQueue;
            frameMutex_ = frameMutex;
            resultMutex_ = resultMutex;
        }
        public void Deal()
        {
            lock (this)
            {
                // type: 1. get frame;2. get result of AI mode.
                if (1 == type_)
                {
                    while (running_)
                    {
                        ScFrame depthFrame = new ScFrame();
                        ScFrameReady frameReady = new ScFrameReady();
                        ScStatus status = VNAPI.VN_GetFrameReady(device_, 1000, ref frameReady);
                        if (status != ScStatus.SC_OK)
                        {
                            Console.WriteLine("[VN_GetFrameReady] fail status:(" + status + ").");
                            continue;
                        }

                        // Get depth frame.
                        if (1 == frameReady.depth)
                        {
                            status = VNAPI.VN_GetFrame(device_, ScFrameType.SC_DEPTH_FRAME, ref depthFrame);
                            if (status == ScStatus.SC_OK && depthFrame.pFrameData != IntPtr.Zero)
                            {
                                frameMutex_.WaitOne();
                                if (frameQueue_.Count >= 6)
                                {
                                    frameQueue_.Dequeue();
                                    frameQueue_.Enqueue(depthFrame);
                                }
                                else
                                {
                                    frameQueue_.Enqueue(depthFrame);
                                }
                                frameMutex_.ReleaseMutex();
                            }
                            else
                            {
                                Console.WriteLine("[VN_GetFrame] fail status:(" + status + ").");
                            }
                        }
                    };
                }
                else
                {
                    while (running_)
                    {
                        ScAinnResult aiResult = new ScAinnResult();
                        ScStatus status = VN_AI_API.VN_AinnModuleGetResult(ainnModule_, 1000, ref aiResult);
                        if (status != ScStatus.SC_OK)
                        {
                            Console.WriteLine("[VN_AinnModuleGetResult] fail status:(" + status + ").");
                            continue;
                        }
                        {
                            resultMutex_.WaitOne();
                            if (resultQueue_.Count >= 6)
                            {
                                resultQueue_.Dequeue();
                                resultQueue_.Enqueue(aiResult);
                            }
                            else
                            {
                                resultQueue_.Enqueue(aiResult);
                            }
                            resultMutex_.ReleaseMutex();
                        }
                    };
                }
                isTestDone_ = true;
            }
            return;
        }

        public bool WaitForTestDone()
        {
            while (!isTestDone_)
            {
                Thread.Sleep(1000);
            }
            return true;
        }

        public void SetRunning(bool running)
        {
            running_ = running;
        }
        
        ScDeviceHandle device_;
        ScAinnModuleHandle ainnModule_;
        bool isTestDone_ = false;
        static ScepterAPI VNAPI;
        static Scepter_AI_API VN_AI_API;
        Int32 type_;
        bool running_;
        Mutex frameMutex_;
        Mutex resultMutex_;
        Queue<ScFrame> frameQueue_;
        Queue<ScAinnResult> resultQueue_;
    }
}
