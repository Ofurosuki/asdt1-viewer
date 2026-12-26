# -*- coding: utf-8 -*-
##
#@file as_dt1_api_enumeration.py
#@version 1.01
#@author Sony Corporation
#@date 2026/06/03
#@brief enumerate AS-DT1 devices\n
#require external file mdf_dll.dll for windows
#@copyright
###########################################################################
#   Copyright 2026 Sony Corporation
#
#   Distributed under the terms of the MIT License.\n
#   The full license is in the file LICENSE, distributed with this software.
###########################################################################
import os,sys
from ctypes import *
import cv2
import platform
import subprocess
from serial.tools import list_ports

DBG_PRINT = 0


if platform.system() == 'Windows':
  import winreg

##
# @class as_dt1_api_enumeration.as_dt1_api_enumeration
# @details 
# enumerate AS-DT1 devices\n
# List AS-DT1 and serial port device
# @param None
# @note Require mdf_dll.dll on same dir for windows

class as_dt1_api_enumeration:
  ##
  # @brief initialize class
  # @details\n
  #- get platform type\n
  #- Regist mdf_dll.dll
  # @param None
  def __init__(self):
    self._pfsys = platform.system()
    if self._pfsys == 'Windows':
      f = os.path.dirname(__file__)+"\\mdf_dll.dll"
      try:
        self._dll = cdll.LoadLibrary(f)
      except:
        if DBG_PRINT:
          print("mdf_dll.dll load fail")

      self._system = "Windows"
    else:
      self._pfnode = platform.node()
      self._pfrelease = platform.release()
      self._pfmachine = platform.machine()
      if self._pfmachine == 'x86_64':
        self._system = "LinuxPC"
      else:
        if (0 <= self._pfnode.find("raspi")) or (0 <= self._pfnode.find("raspberrypi")):
          self._system = "raspi"
        elif 0 <= self._pfrelease.find("tegra"):
          self._system = "jetson"
        else:
          self._system = "unknown"
    #print(self._system)


  ##
  # @brief _find_linux_uvcdev
  # @details find AS-DT1 UVC Port for linux
  # @param None
  # @return available UVC  devices strings list\n
  # [' ', '1:AS-DT1_0001', '2:AS-DT1_0002']
  def _find_linux_uvcdev(self):
      uvc_dev=[" "]
      uvc_fix=[" "]

      # search /dev/videoX
      dir_file = os.listdir("/dev")
      for f in dir_file:
        pos1 = f.find("video")
        if 0 <= pos1:
          # ['0:W:170 H:140']
          uvc_dev.append("{0}:".format(f[pos1+5:]))
          
      no = 0
      # use v4l2-ctl for linux
      if(len(uvc_dev)>1):
        uvc_cnt = -1
        for dev_cnt in uvc_dev:
          uvc_cnt += 1
          #print(dev_cnt)
          if dev_cnt == " ":
            continue
          ps_no = dev_cnt[0:len(dev_cnt)-1]
          ps_name = dev_cnt
          try:
            no = int(ps_no)
          except:
            ps_no = 0
            continue

          ps_cmd = "v4l2-ctl --all -d /dev/video{0}".format(ps_no)
          #print(ps_cmd)
          proc = subprocess.Popen(ps_cmd.split(), stdout=subprocess.PIPE)
          out_b = proc.communicate()[0]
          out_str = out_b.decode('utf-8')

          out_str_list = out_str.split('\n')
          # grep Serial
          serial =""
          model =""
          wid_hei =""
          for line in out_str_list:
            line_list = line.split()
            if len(line_list) > 0 and line_list[0] == "Model":
              #print(line_list)
              if len(line_list) > 2:
                model = line_list[2]
            if len(line_list) > 0 and line_list[0] == "Serial":
              #print(line_list)
              if len(line_list) > 2:
                serial = line_list[2]
            if len(line_list) > 0 and line_list[0] == "Width/Height":
              # 800/504
              #print(line_list)
              if len(line_list) > 2:
                 wid_hei = line_list[2]

          if wid_hei != "":
            if serial != "":
              #'1:AS-DT1_0001'
              uvc = "{0}:{1}_{2}".format(ps_no, model, serial)
              uvc_fix.append(uvc)

      return uvc_fix

  ##
  # @brief find AS-DT1 UVC device
  # @details find AS-DT1 UVC Port for windows
  # return AS-DT1 and UVC Camera information list
  # @param None
  # @return dev_list\n
  # @return available UVC  devices strings list\n
  # [' ', '1:AS-DT1_0001', '2:AS-DT1_0002']
  #
  def _find_win_mf_dev(self):
    dev_list_sort = []
    if self._dll != None :
      data = (c_char * 24000)()
      recv = self._dll.FindDevice(byref(data))
      media = data.value.decode()
      # ex. camera0:AS-DT1 parent:\\?\usb#vid_054c&pid_0fc4&mi_02#8&8cdafd3&0&0001#

      mediasp =media.split("\n")
      meddev = []
      medcnt=0
      for mcnt in mediasp:
        pos0 = mcnt.find("camera")
        if pos0 < 0:
          continue
        pos1 = mcnt.find(":")
        pos2 = mcnt.find("parent:")
        pos3 = mcnt.find("vid_")
        pos4 = mcnt.find("pid_")
        pos5 = mcnt[pos4:].find("#")
        pos6 = mcnt[pos4:].rfind("&")
        # ex. ['AS-DT1', 'vid_054c&pid_0fc4', '8&8cdafd3&0']
        meddev.append([mcnt[pos1+1:pos2-1], mcnt[pos3:pos4+8], mcnt[pos4+pos5+1:pos4+pos6]])
        medcnt += 1

      #print("meddev:{0}".format(meddev))

      dev_list_ser = []
      # get Path(with SerialNumber) from VIDPID
      for pcnt in range(medcnt):
        # ex 'VID_054C&PID_0FC4'
        findvid = meddev[pcnt][1]

        # one VIDPID, one loop
        retcont = True
        for cnt in range(pcnt):
          if findvid == meddev[cnt][1]:
            retcont = False
            break
        if retcont == False:
          continue

        # ex
        #AS-DT1
        #HKEY_LOCAL_MACHINE\SYSTEM\CurrentControlSet\Enum\USB\VID_054C&PID_0FC4\0001
        # open HKEY_LOCAL_MACHINE\SYSTEM\CurrentControlSet\Enum\USB\VID_054C&PID_0FC4
        subkey = "SYSTEM\\CurrentControlSet\\Enum\\USB\\{0}".format(meddev[pcnt][1])
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, subkey)
        subKeyNum, valueNum, modifiedDate = winreg.QueryInfoKey(key)
        for i in range(subKeyNum):
          # ex. 0001
          num_serial = winreg.EnumKey(key, i)
          # ex. HKEY_LOCAL_MACHINE\SYSTEM\CurrentControlSet\Enum\USB\VID_054C&PID_0FC4\0001
          subkeyser = "SYSTEM\\CurrentControlSet\\Enum\\USB\\{0}\\{1}".format(meddev[pcnt][1], num_serial)
          keyser = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, subkeyser)
          try:
            num_parent = winreg.QueryValueEx(keyser,"ParentIdPrefix")
            #winreg ser:VID_054C&PID_0FC4 0001
            #('8&8CDAFD3&0', 1)
            # ex. '8&8CDAFD3&0'
            parent = num_parent[0]
          except:
            if DBG_PRINT:
              print("Skip subkeyser:{0}".format(subkeyser))
            parent = ""
          winreg.CloseKey(keyser)
          # ex. 'vid_054c&pid_0fc4\0001'
          serialpath = "{0}\\{1}".format(meddev[pcnt][1], num_serial)

          # matching MED InstanceId and serial's ParentIdPrefix
          # make medcnt, modelname, serial
          # 0, 'AS-DT1', 'VID_054C&PID_0FC4\\0001'
          for ppcnt in range(medcnt):
            # find Registrory parent == MED instanceId
            # '8&8CDAFD3&0'
            if meddev[ppcnt][2].upper() == parent.upper():
              #sbuf = "med {0} inst:{1} serial {2} parent:{3} serial:{4}".format(
              #  ppcnt, meddev[ppcnt][2], num_serial, parent, serialpath)
              #print(sbuf)
              # ex. [0, 'AS-DT1', 'vid_054c&pid_0fc4\0001', '8&8cdafd3&0']
              dev_list_ser.append([ppcnt, meddev[ppcnt][0], serialpath, meddev[ppcnt][2]])
              break

        winreg.CloseKey(key)

      for cnt in range(medcnt):
        for pcnt in range(medcnt):
          no, name, ser, inst = dev_list_ser[pcnt]
          if cnt == no:
            dev_list_sort.append(dev_list_ser[pcnt])
            break

      uvc_dev=[" "]
      if(medcnt != 0):
        dev_list = dev_list_sort
        #print("MED Dev:{0}".format(dev_list))
        #MED Dev:[[1, 'AS-DT1', 'VID_054C&PID_0FC4\\0001', '8&8CDAFD3&0']]
        uvc_cnt = 0
        medcnt=0
        for udev in dev_list:
          # Camera DeviceNumber
          pos3 = udev[1].find("AS-DT1")
          if 0 <= pos3:
            devcnt=0
            for dev in dev_list:
              # search MED Device
              [no, name, path, inst] = dev
              pos1 = path.rfind("\\")
              if 0 <= pos1:
                pos2 = name.find("AS-DT1")
                # search AS-DT1
                if 0 <= pos2:
                  # found udev and dev AS-DT1
                  if medcnt <= devcnt:
                    # num of cameras
                    path_ser = path[pos1+1:]
                    new = "{0}:{1}_{2}".format(no, udev[1], path_ser)
                    # add SerialNumber
                    # '0:AS-DT1' to '0:AS-DT1_0001'
                    uvc_dev.append(new)
                    medcnt = devcnt + 1
                    break
              devcnt += 1
          uvc_cnt += 1
    return uvc_dev

  ##
  # @brief get uvc device list
  # @details find UVC Port and filterd by AS-DT1's VID/PID
  # @param non
  # @return available UVC  devices strings list\n
  # [' ', '1:AS-DT1_0001', '2:AS-DT1_0002']\n
  # Same as GUI select box strings
  def get_uvc_list(self):
      if self._pfsys == 'Windows':
        uvc_dev = self._find_win_mf_dev()
      else: # For linux
        uvc_dev = self._find_linux_uvcdev()
      return uvc_dev


  ##
  # @brief list up COM ports 
  # @details
  # list up AS-DT1 CDC Port and General UART devices\n
  # AS-DT1 CDC Port is filtered by AS-DT1's VID/PID\n
  # Used by serial.tools.list_ports
  # @param non
  # @return 
  # ( [asdt1_dev],[uart_dev] )\n
  # ([' ', 'COM12 AS-DT1_0001', 'COM23 AS-DT1_0002'],\n
  # [' ', 'COM14 USB serial device (COM14)'])\n
  # Same as GUI select box strings
  def get_uart_list(self):
      # find com port
      # port found
      plist = []
      asdt1_dev = [" "]
      uart_dev = [" "]
      ports = list_ports.comports()    # get port list
      for p in ports:
        # p.device:COM5
        # p.description:USB SerialDev (COM5)
        # p.hwid:USB VID:PID=054C:0FC4 SER=0001
        # p.vid:0x0FC4
        # p.pid:0x054C
        # p.serial_number:"0001"
        # non visible Bluetooth and Intel(R) Active
        pos2 = (0 < p.description.find("Bluetooth"))
        pos3 = (0 < p.description.find("Intel(R) Active Management Technology"))
        if(p.vid == 0x054c and p.pid == 0xfc4):
          asdt1_dev.append("{0} AS-DT1_{1}".format(p.device,p.serial_number))
        elif(pos2 or pos3):
          pass
        else:
          uart_dev.append("{0} {1}".format(p.device,p.description))
      return asdt1_dev,uart_dev

  ##
  # @brief get AS-DT1 and Serail , UVC Port list
  # @param None
  # @return ([asdt1_dev], [uvc_dev], [uart_dev])\n
  #([' ', 'COM10 AS-DT1_0001', 'COM13 AS-DT1_0002'], \n
  # [' ', '1:AS-DT1_0001', '2:AS-DT1_0002'],\n
  # [' ', 'COM14 USB serial device (COM14)'])\n
  # Same as GUI select box strings
  def get_port_list(self):
    asdt1_dev, uart_dev = self.get_uart_list()
    uvc_dev = self.get_uvc_list()
    if DBG_PRINT:
      print(asdt1_dev)
      print(uvc_dev)
    return asdt1_dev, uvc_dev, uart_dev

  ##
  # @brief get_port_from_serial_number
  # @details find USB COM and USB UVC Port from serial number
  # @param serial_number
  # @return com, uvc  
  # com port device name anc OpenCV UVC device number\n
  # ('COM10', '1')
  def get_port_from_serial_number(self, serial_number=None):
    if serial_number == None:
      return None,None

    com = ""
    uvc = ""
    serlen = len(serial_number)
    usb_dev, uvc_dev, uart_dev = self.get_port_list()
    for dev in usb_dev:
      pos1 = dev.find("AS-DT1_")
      if 0 < pos1:
        devlen = len(dev[pos1:])
        if 0 < dev[pos1:].find(serial_number):
          if serlen+7 == devlen:
            pos2 = dev.find(" ")
            com = dev[:pos2]
            break

    for dev in uvc_dev:
      pos1 = dev.find("AS-DT1_")
      if 0 < pos1:
        devlen = len(dev[pos1:])
        if 0 < dev[pos1:].find(serial_number):
          if serlen+7 == devlen:
            pos2 = dev.find(":")
            uvc = dev[:pos2]
            break
    return com, uvc


# @cond TEST
##  unit test find AS-DT1 UVC and SerialNumber
if __name__ == "__main__":
  c = as_dt1_api_enumeration()
  print( c.get_port_list())
  print("-----------")
  print( c.get_uart_list())
  print("-----------")
  print( c.get_uvc_list())
  print("-----------")
  print(c.get_port_from_serial_number("1234567"))
  print(c.get_port_from_serial_number("9000001"))
#@endcond
