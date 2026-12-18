from API.ScepterDS_define import * 
import platform
import os
import ctypes
import sys
from ctypes import *
import atexit
from typing import Optional

gCallbackFuncList=[]
system_ = platform.system().lower()
machine_ = platform.machine().lower()
architecture_ = platform.architecture()[0]
# print('system:',system_)
# print('machine_:',machine_)
# print('architecture:',architecture_)
currentPath = sys.path[0]
pos = currentPath.find('MultilanguageSDK')
if system_ == 'linux':
    if machine_ == 'x86_64':
        os_info = os.uname()
        #print('os_info:',type(os_info))
        system_info = os_info.version
        #print('version:',system_info)
        if system_info.find('16.04') != -1:
            libpath = os.path.abspath(currentPath[:pos] + "BaseSDK/Ubuntu16.04/Lib/libScepter_ai_api.so")
            #print(libpath)
            sc_cam_lib = cdll.LoadLibrary(libpath)
        else:
            libpath = os.path.abspath(currentPath[:pos] + "BaseSDK/Ubuntu/Lib/libScepter_ai_api.so")
            #print(libpath)
            sc_cam_lib = cdll.LoadLibrary(libpath)
    elif machine_ == 'aarch64':
        libpath = os.path.abspath(currentPath[:pos] + "BaseSDK/AArch64/Lib/libScepter_ai_api.so")
        #print(libpath)
        sc_cam_lib = cdll.LoadLibrary(libpath)
    else:
        print('do not supported OS', system_, machine_)
        exit()
elif platform.system() == 'Windows':
    if machine_ == 'amd64':
        if architecture_ == '64bit':
            libpath = os.path.abspath(currentPath[:pos] + "BaseSDK/Windows/Bin/x64/Scepter_ai_api.dll")
            #print(libpath)
            sc_cam_lib = cdll.LoadLibrary(libpath)
        else:
            libpath = os.path.abspath(currentPath[:pos] + "BaseSDK/Windows/Bin/x86/Scepter_ai_api.dll")
            #print(libpath)
            sc_cam_lib = cdll.LoadLibrary(libpath)
    else:
        print('do not supported OS', system_, machine_)
        exit()
else:
    print('do not supported OS', system_, machine_)
    exit()

# --------------------------
# ScepterTofAI
# --------------------------
class ScepterTofAI():
    ai_handle = c_void_p(0)
    def __init__(self):       
        self.ai_handle = c_void_p(0)

    def __del__(self):
        self.ai_handle = c_void_p(0)

    def scOpenAinnModuleByIP(self,  ip=c_char_p()):
        if ip:
            return sc_cam_lib.scOpenAinnModuleByIP(ip, byref(self.ai_handle))
        else:
            return ScReturnStatus.SC_INPUT_POINTER_IS_NULL, 0

    def scAinnModuleSetEnabled(self, enable =  c_bool(True)):
        return sc_cam_lib.scAinnModuleSetEnabled(self.ai_handle, enable)

    def scAinnModuleGetEnabled(self):
        enable = c_bool(True)
        return sc_cam_lib.scAinnModuleGetEnabled(self.ai_handle, byref(enable)), enable.value

    def scAinnModuleSetParam(self, in_data: bytes, out_capacity: int = 1024):
        in_buf = create_string_buffer(in_data)
        in_size = c_uint32(len(in_data))
        out_buf = create_string_buffer(out_capacity)
        out_size = c_uint32(out_capacity)
        status = sc_cam_lib.scAinnModuleSetParam(self.ai_handle, in_buf, in_size, out_buf, byref(out_size))
        return status, out_buf.raw[:out_size.value] , out_size.value

    def scAinnModuleGetParam(self, in_data: bytes, out_capacity: int = 1024):
        in_buf = create_string_buffer(in_data)
        in_size = c_uint32(len(in_data))
        out_buf = create_string_buffer(out_capacity)
        out_size = c_uint32(out_capacity)
        status = sc_cam_lib.scAinnModuleGetParam(self.ai_handle, in_buf, in_size, out_buf, byref(out_size))
        return status, out_buf.raw[:out_size.value] , out_size.value

    def scAinnModuleSetWorkMode(self, mode = ScAINNModuleMode(0)):
        return sc_cam_lib.scAinnModuleSetWorkMode(self.ai_handle, mode.value)

    def scAinnModuleGetWorkMode(self):
        mode = c_uint8(0)
        return sc_cam_lib.scAinnModuleGetWorkMode(self.ai_handle, byref(mode)), mode.value

    def scAinnModuleTriggerOnce(self):
        return sc_cam_lib.scAinnModuleTriggerOnce(self.ai_handle)

    def scAinnModuleGetResult(self, waitTime = c_uint32(1000)):
        pAIResult = ScAINNResult()
        return sc_cam_lib.scAinnModuleGetResult(self.ai_handle, waitTime, byref(pAIResult)), pAIResult

    def scCloseAinnModule(self):
        return sc_cam_lib.scCloseAinnModule(byref(self.ai_handle))