# -*- coding: utf-8 -*-
##
#@file as_dt1_api_pcd.py
#@version 1.01
#@author Sony Corporation
#@date 2026/06/03
#@brief cdc API AS-DT1 devices
#@copyright
###########################################################################
#   Copyright 2026 Sony Corporation
#
#   Distributed under the terms of the MIT License.\n
#   The full license is in the file LICENSE, distributed with this software.
###########################################################################
from ctypes import *
import os
import sys
import time
import serial
from serial.tools import list_ports
import numpy as np
import math
import platform

DBG_PRINT = 0


path = os.getcwd()
pos1 = path.find("API")
if 0 <= pos1:
  # for UNIT TEST
  from as_dt1_api_enumeration import as_dt1_api_enumeration as tofenum
else:
  from .as_dt1_api_enumeration import as_dt1_api_enumeration as tofenum

pfsys = platform.system()

##@class as_dt1_api_pcd
# @brief AS-DT1 point cloud processing class
# @details class detail
class as_dt1_api_pcd():

  ## Size of Macro Pixel Table.
  # @details 0: 2x2, 1: 2x3, 2: 3x2, 3: 3x3
  _MPSIZETBL = np.array(
   [[2,2],[2,3],[3,2],[3,3]])

  ## convert MP Coordinate to picture order
  # @details DP define order to MP Table\n
  # Bank0(0-23)->1st row, Bank0(24-47)-> 3rd row, Bank1(0-23)->2nd row, Bank1(24-47)->4th row\n
  # BANK definition 0  1  2  3  4  5  6  7  8  9 10 11
  _MPDATATBL_MPXY = np.array(
    [0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,
     48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,
     24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,
     72,73,74,75,76,77,78,79,80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,
     96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116,117,118,119,
     144,145,146,147,148,149,150,151,152,153,154,155,156,157,158,159,160,161,162,163,164,165,166,167,
     120,121,122,123,124,125,126,127,128,129,130,131,132,133,134,135,136,137,138,139,140,141,142,143,
     168,169,170,171,172,173,174,175,176,177,178,179,180,181,182,183,184,185,186,187,188,189,190,191,
     192,193,194,195,196,197,198,199,200,201,202,203,204,205,206,207,208,209,210,211,212,213,214,215,
     240,241,242,243,244,245,246,247,248,249,250,251,252,253,254,255,256,257,258,259,260,261,262,263,
     216,217,218,219,220,221,222,223,224,225,226,227,228,229,230,231,232,233,234,235,236,237,238,239,
     264,265,266,267,268,269,270,271,272,273,274,275,276,277,278,279,280,281,282,283,284,285,286,287,
     288,289,290,291,292,293,294,295,296,297,298,299,300,301,302,303,304,305,306,307,308,309,310,311,
     336,337,338,339,340,341,342,343,344,345,346,347,348,349,350,351,352,353,354,355,356,357,358,359,
     312,313,314,315,316,317,318,319,320,321,322,323,324,325,326,327,328,329,330,331,332,333,334,335,
     360,361,362,363,364,365,366,367,368,369,370,371,372,373,374,375,376,377,378,379,380,381,382,383,
     384,385,386,387,388,389,390,391,392,393,394,395,396,397,398,399,400,401,402,403,404,405,406,407,
     432,433,434,435,436,437,438,439,440,441,442,443,444,445,446,447,448,449,450,451,452,453,454,455,
     408,409,410,411,412,413,414,415,416,417,418,419,420,421,422,423,424,425,426,427,428,429,430,431,
     456,457,458,459,460,461,462,463,464,465,466,467,468,469,470,471,472,473,474,475,476,477,478,479,
     480,481,482,483,484,485,486,487,488,489,490,491,492,493,494,495,496,497,498,499,500,501,502,503,
     528,529,530,531,532,533,534,535,536,537,538,539,540,541,542,543,544,545,546,547,548,549,550,551,
     504,505,506,507,508,509,510,511,512,513,514,515,516,517,518,519,520,521,522,523,524,525,526,527,
     552,553,554,555,556,557,558,559,560,561,562,563,564,565,566,567,568,569,570,571,572,573,574,575])

  ## MIPI Data to picture order
  #@details Bank0(0-23)->1st row, Bank0(24-47)-> 2nd row, Bank1(0-23)->13th row, Bank1(24-47)->14th row\n
  # \code
  # lighting order   0  6  2  8  4 10  1  7  3   9 5 11
  #                  *
  #                     *
  #                              *
  #                                 *
  #                                          *
  #                                              *
  #                        *
  #                           *
  #                                    *
  #                                       *
  #                                                *
  #                                                   *
  _MPDATATBL = np.array(
    [0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,
     48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,
     288,289,290,291,292,293,294,295,296,297,298,299,300,301,302,303,304,305,306,307,308,309,310,311,
     336,337,338,339,340,341,342,343,344,345,346,347,348,349,350,351,352,353,354,355,356,357,358,359,
     96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116,117,118,119,
     144,145,146,147,148,149,150,151,152,153,154,155,156,157,158,159,160,161,162,163,164,165,166,167,
     384,385,386,387,388,389,390,391,392,393,394,395,396,397,398,399,400,401,402,403,404,405,406,407,
     432,433,434,435,436,437,438,439,440,441,442,443,444,445,446,447,448,449,450,451,452,453,454,455,
     192,193,194,195,196,197,198,199,200,201,202,203,204,205,206,207,208,209,210,211,212,213,214,215,
     240,241,242,243,244,245,246,247,248,249,250,251,252,253,254,255,256,257,258,259,260,261,262,263,
     480,481,482,483,484,485,486,487,488,489,490,491,492,493,494,495,496,497,498,499,500,501,502,503,
     528,529,530,531,532,533,534,535,536,537,538,539,540,541,542,543,544,545,546,547,548,549,550,551,
     24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,
     72,73,74,75,76,77,78,79,80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,
     312,313,314,315,316,317,318,319,320,321,322,323,324,325,326,327,328,329,330,331,332,333,334,335,
     360,361,362,363,364,365,366,367,368,369,370,371,372,373,374,375,376,377,378,379,380,381,382,383,
     120,121,122,123,124,125,126,127,128,129,130,131,132,133,134,135,136,137,138,139,140,141,142,143,
     168,169,170,171,172,173,174,175,176,177,178,179,180,181,182,183,184,185,186,187,188,189,190,191,
     408,409,410,411,412,413,414,415,416,417,418,419,420,421,422,423,424,425,426,427,428,429,430,431,
     456,457,458,459,460,461,462,463,464,465,466,467,468,469,470,471,472,473,474,475,476,477,478,479,
     216,217,218,219,220,221,222,223,224,225,226,227,228,229,230,231,232,233,234,235,236,237,238,239,
     264,265,266,267,268,269,270,271,272,273,274,275,276,277,278,279,280,281,282,283,284,285,286,287,
     504,505,506,507,508,509,510,511,512,513,514,515,516,517,518,519,520,521,522,523,524,525,526,527,
     552,553,554,555,556,557,558,559,560,561,562,563,564,565,566,567,568,569,570,571,572,573,574,575])


  def __init__(self):

    self._openserial = False ## communication establish flag

    self._ser = None ## communication port file handle

    self._com_number = ""  ## communication port name

    # instance Variable
    self.firmware_kind = ""  ## current flmode
    
    self.firmware_version = "" ## AS-DT1 firmware version
    
    self.setting_data_version = "" ## AS-DT1 sensor registor setting version
    
    self.serial_number = "" ## AS-DT1 serial number
    
    self.module_serial_number = "" ## AS-DT1 sensor module serial number

    self.cdc_status = "" ## USB CDC connection status
    
    self.uart_status = "" ## UART COM connection status
    
    self.return_status = None  ## Function execution result

    ## current flmode\n
    # instance Variable\n
    # 1:20M,2:30MSTD,3:30M15F,4,30M30F,5:40M
    self.flmode = "30mstd"

    ## current mesursment data output format\n
    # instance Variable\n
    # ascii:Z 1st peak\n
    # binary:XYZ 1st,2nd peak binary\n
    # binz:Z 1st peak binary
    self.cdc_uart_format = "ascii"

    ## use imu yes/no
    self.use_imu = False

    ## use uart firm yes/no
    self._uartfirm = False

    ## uart bitrate\n
    # 115200 , 230400 , 460800 , 921600
    self._bitrate = 921600

    ## sendcmd print yes/no
    self._cmdprint = 0

    ## min measure depth
    self._range_min = 0

    ## max measure depth
    self._range_max = 50000

    ## timestamp
    self.timestamp = ""

    ## instance Variable
    # make MPxy 24*24
    # MPDef info picture like order
    self.mpdef_xywh = np.empty((24*24,4))

    ## invert _MPDATATBL
    self._xyDataTbl = np.empty((24*24), np.uint32)

    ## calc invert _MPDATATBL
    self._conv_mp_to_cnt()

    ## svm parameters [576][2](float32) (X/Z,Y/Z)
    self.svm_xyz = np.zeros((24*24,2), np.float32)

    ## as_dt1_api_enumeration instance
    self._apienum = tofenum()

  ##@brief convert mp table
  # @details make  _xyDataTbl from inverted _MPDATATBL
  # @param none
  # @return none
  def _conv_mp_to_cnt(self):
    for xycnt in range(24*24):
      # Inverse transformation xycnt to mp
      mp = as_dt1_api_pcd._MPDATATBL[xycnt]
      self._xyDataTbl[mp] = xycnt

  ##@brief instance_method change flstart
  # @details change measurement mode by flstart\n
  # Conrtol port should be set.(USB com port or uart port , bitrate or serial number)\n
  # This fuction change measurement mode and get informations (ex. version,serial number)\n
  # @param firmware_kind target measurement mode (30mstd etc.)
  # @param cdc_port control port name for USB CDC connection
  # @param uart_port control port name for UART connection
  # @param uart_bitrate control port bitrate for UART connection
  # @param serial_number target AS-DT1 serial number for searching USB CDC connection
  # @return flstart mesuesment mode
  # @return serial number
  def com_change_flstart(self, firmware_kind=None, cdc_port="", uart_port="", uart_bitrate=0, serial_number=""):

    kind = firmware_kind
    cport = cdc_port
    uport = uart_port
    bitr = uart_bitrate

    if DBG_PRINT:
      sbuf = "change kind:{0} usb:{1} uart:{2} bitr:{3} s/n:{4}".format(
        kind, cport, uport, bitr, serial_number)
      print(sbuf)

    # open -> flstart -> reboot -> open -> confirm -> close -> open apri
    d_ver = ""
    d_port = ""
    d_bitr = 0
    d_serialnum = serial_number
    if cport == "" and d_serialnum != "":
      time.sleep(1)
      cport, d_uvc = self._apienum.get_port_from_serial_number(serial_number=d_serialnum)
      if DBG_PRINT:
        print("cport:<{0}> s/n:<{1}>".format(cport, d_serialnum))

    for cnt in range(2):
      if cnt == 1:
        # second boot find usb port
        if cport == "":
          time.sleep(1)
          cport, d_uvc = self._apienum.get_port_from_serial_number(serial_number=d_serialnum)

      if DBG_PRINT:
        print("cport:<{0}> uport:<{1}> s/n:<{2}>".format(cport, uport, d_serialnum))

      # confirm cdc
      if cport != "":
        if DBG_PRINT:
          print ("cport!")
        try:
          if cnt ==0:
            self._ser = self.com_open_com (serial_port=cport, bitrate=0, timeout=0.5)
            d_serialnum = self.serial_number
          else:
            self._ser = self.com_open_com (bitrate=0, timeout=0.5, serial_number=d_serialnum)
            if cport != self._com_number:
              if DBG_PRINT:
                print("change com {0} to {1}".format(self._com_number, cport))
              cport = self._com_number

          cmd = "ver"
          if DBG_PRINT:
            print("current md:{0} serial:{1}".format(self.firmware_kind, self.serial_number))
            print("cmd {0} {1} {2}".format(cport, d_bitr, cmd))
          recv = self.com_send_recv(self._ser, cmd)
          if DBG_PRINT:
            print("close {0} {1}".format(uport, d_bitr))
          self.com_close_com (self._ser)
          self._ser = None
          #print(recv)
          if 0 <= recv.find("Version"):
            d_ver = recv
            d_port = cport
            d_bitr = 0
        except:
          cport = ""
          if (self._ser != None):
            if DBG_PRINT:
              print("close {0}".format(cport))
            self.com_close_com (self._ser)
            self._ser = None
        if DBG_PRINT:
          print ("cport end!")

      # confirm uart
      if cport == "" and uport != "":
        if DBG_PRINT:
          print ("uport!")
        for bcnt in range(4):
          if bcnt==0:
            d_bitr = 115200
          elif bcnt==1:
            d_bitr = 230400
          elif bcnt==2:
            d_bitr = 460800
          elif bcnt==3:
            d_bitr = 921600
          else:
            d_bitr = 115200

          try:
            self._ser = None
            self._ser = self.com_open_com (serial_port=uport, bitrate=d_bitr, timeout=0.5)
            cmd = "ver"
            if DBG_PRINT:
              print("current md:{0} serial:{1}".format(self.firmware_kind, self.serial_number))
              print("cmd {0} {1} {2}".format(uport, d_bitr, cmd))
            recv = self.com_send_recv(serial_fh=self._ser, command=cmd)
            if DBG_PRINT:
              print("close {0} {1}".format(uport, d_bitr))
            self.com_close_com (self._ser)
            self._ser = None
            if DBG_PRINT:
              print(recv)
            if 0 <= recv.find("Version"):
              d_ver = recv
              d_port = uport
              if DBG_PRINT:
                print("detect uart bit {0} {1}".format(uport, d_bitr))
              if cnt ==0:
                d_serialnum = self.serial_number
              break
          except:
              if (self._ser != None):
                if DBG_PRINT:
                  print("close {0} {1}".format(uport, d_bitr))
                self.com_close_com (self._ser)
                self._ser = None
              if DBG_PRINT:
                print("not match uart bit {0} {1}".format(uport, d_bitr))
              time.sleep(1.5)
              d_bitr = 0
              continue
        if DBG_PRINT:
          print ("uport end!")

        # no uart port
        if d_bitr == 0:
          if DBG_PRINT:
            print("Status:uart port not found")
          return "None", "0000"

      if DBG_PRINT:
        print("port:{0} bitr:{1}".format(d_port, d_bitr))
      if d_port == "":
        return "None", "0000"

      self._ser = self.com_open_com (serial_port=d_port, bitrate=d_bitr, serial_number=d_serialnum)
      #self._ser = self.com_open_com (bitrate=d_bitr, serial_number=self.serial_number)
      if DBG_PRINT:
        print("md:{0} serial:{1}".format(self.firmware_kind, self.serial_number))

      self.cdc_status = ""
      self.uart_status = ""
      recv = self.com_send_recv(serial_fh=self._ser, command="cstatus")
      dd = recv
      # self.cdc_status = "USB SS/UART 115200"
      if "cstatus" in dd:
        # not UART Disable / Disconnect
        pos1 = dd.find("UART D")
        if pos1 < 0:
          pos1 = dd.find("UART")
          pos2 = dd[pos1:].find('\r')
          self.uart_status = dd[pos1:pos1+pos2]
          if DBG_PRINT:
            print("cstatus <{0}>".format(self.uart_status))
        # not CDC Disable / Disconnect
        pos1 = dd.find("USB D")
        if pos1 < 0:
          pos1 = dd.find("USB")
          pos2 = dd[pos1:].find('\r')
          self.cdc_status = dd[pos1:pos1+pos2]
          if DBG_PRINT:
            print("cstatus <{0}>".format(self.cdc_status))

      if kind == 1:
        # usb cdc
        if 0 <= self.firmware_kind.find("CDC"):
          self.com_close_com (self._ser)
          self._ser = None
          if DBG_PRINT:
            print("now CDC")
          return "CDC", self.serial_number
        else:
          cmd = "flstart cdc"
          if DBG_PRINT:
            print("Status:change firmware {0} to CDC".format(kind))
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "reboot"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send(self._ser, cmd)
          time.sleep(0.5)
          self.com_close_com (self._ser)
          self._ser = None
          uport = ""
          time.sleep(5.0)
          continue

      elif kind == 2:
        # extuart
        if 0 <= self.firmware_kind.find("Uart") and (d_bitr == bitr):
          self.com_close_com (self._ser)
          self._ser = None
          if DBG_PRINT:
            print("now Uart")
          return "Uart", self.serial_number
        else:
          if DBG_PRINT:
            sbuf = "Status:change firmware {0}({1}) to Uart ({2})".format(
              kind, d_bitr, bitr)
            print(sbuf)
          cmd = "fluart {0}".format(bitr)
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "flstart extuart"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "reboot"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send(self._ser, cmd)
          time.sleep(0.5)
          self.com_close_com (self._ser)
          self._ser = None
          time.sleep(5.0)
          continue

      elif kind == 3:
        # usb intensity
        if 0 <= self.firmware_kind.find("Inten"):
          self.com_close_com (self._ser)
          self._ser = None
          if DBG_PRINT:
            print("now Inten")
          return "Inten", self.serial_number
        else:
          if DBG_PRINT:
            print("Status:change firmware {0} to Inten".format(kind))
          cmd = "flstart inten  "
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "reboot         "
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send(self._ser, cmd)
          time.sleep(0.5)
          self.com_close_com (self._ser)
          self._ser = None
          uport = ""
          time.sleep(7.0)
          continue

      elif kind == 4:
        # usb update
        if 0 <= self.firmware_kind.find("Update") and 0 <= self.cdc_status.find("USB"):
          self.com_close_com (self._ser)
          self._ser = None
          if DBG_PRINT:
            print("now cdc Update")
          return "Update(USB)", self.serial_number
        else:
          if DBG_PRINT:
            print("Status:change firmware {0} to Update".format(kind))
          cmd = "flstart update"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "reboot"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send(self._ser, cmd)
          self.com_close_com (self._ser)
          self._ser = None
          uport = ""
          time.sleep(5.0)
          continue

      elif kind == 5:
        # uart update
        if 0 <= self.firmware_kind.find("Update") and (d_bitr == bitr) and (0 <= self.uart_status.find("UART")):
          self.com_close_com (self._ser)
          self._ser = None
          if DBG_PRINT:
            print("now uart Update")
          return "Update(UART)", self.serial_number
        else:
          if DBG_PRINT:
            sbuf = "Status:change firmware {0}({1}) to Update ({2})".format(
              kind, d_bitr, bitr)
            print(sbuf)
          cmd = "fluart {0}".format(bitr)
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "flstart uartupdate"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "reboot"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send(self._ser, cmd)
          time.sleep(0.5)
          self.com_close_com (self._ser)
          self._ser = None
          time.sleep(5.0)
          continue

      elif kind == 6:
        # usb hist
        if 0 <= self.firmware_kind.find("Hist"):
          self.com_close_com (self._ser)
          self._ser = None
          if DBG_PRINT:
            print("now Hist")
          return "Hist", self.serial_number
        else:
          if DBG_PRINT:
            print("Status:change firmware {0} to Hist".format(kind))
          cmd = "flstart hist"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send_recv(self._ser, cmd)
          cmd = "reboot"
          if DBG_PRINT:
            print(cmd)
          recv = self.com_send(self._ser, cmd)
          time.sleep(0.5)
          self.com_close_com (self._ser)
          self._ser = None
          uport = ""
          time.sleep(5.0)
          continue

      else:
        if DBG_PRINT:
          print("unknown kind")
        self.com_close_com (self._ser)
        self._ser = None
        time.sleep(1.0)
        return "None", self.serial_number

    return "None", self.serial_number


  ##@brief instance_method change flmode
  # @details change mesurment range by flmdoe
  # Conrtol serial port file handle should be set.\n
  # This fuction change flmode.
  # The serial port is closed and terminated.
  # @param serial_fh serial communication file handle
  # @param flmode 20m/30mstsd/30m15f/30m30f/40m
  # @return false:no change, true:change
  def com_change_flmode(self, serial_fh=None, flmode=None):
      if DBG_PRINT:
        print("change:{0}".format(flmode))
      if flmode == self.flmode:
        if DBG_PRINT:
          print("no change")
        # close com
        self.com_close_com (serial_fh)
        return False
      else:
        if DBG_PRINT:
          print("Status:mode change start")

        if self._uartfirm == False:
          waittm = 0.5
        else:
          waittm = 1.5
        time.sleep(waittm)
        # stop fsync
        cmd = "fsync 0"
        recv = self.com_send_recv(serial_fh, cmd)
        time.sleep(1.0)

        # change flmode
        cmd = "flmode {0}".format(flmode)
        recv = self.com_send_recv(serial_fh, cmd)
        if DBG_PRINT:
          print(cmd)
          print("Status:mode change flmode")
        # reboot AS-DT1
        cmd = "reboot".format()
        recv = self.com_send(serial_fh, cmd)
        time.sleep(0.5)
        # close com
        self.com_close_com (serial_fh)
        if DBG_PRINT:
          print("reboot")
          print("Status:mode change reboot (wait for a while)")
        return True

  ##@brief instance_method com_get_tofinfo
  # @details Get device information from AS-DT1.\n
  # Sensor S/N,ID,FMTVER, ToF Ver, S/N, REG, mode\n
  # set self.module_serial_number : sensor module serial number\n
  # self.flmode : flmode measurement range\n
  # self.firmware_version : AS-DT1 version\n
  # self.serial_number : AS-DT1 serial number\n
  # self.setting_data_version : sensor registor setting version\n
  # self.firmware_kind : measurement mode\n
  # self.uart_status : UART connection status\n
  # self.cdc_status : USB CDC connection status\n
  # self.mpdef_xywh : get mpdef data from AS-DT1\n
  # self.svm_xyz : get svminfo data from AS-DT1
  # @param serial_fh serial communication file handle
  # @return self.firmware_version, self.setting_data_version, self.serial_number\n
  # self.flmode, self.module_serial_number
  def com_get_tofinfo(self, serial_fh=None):

      self.module_serial_number = ""
      self.flmode = ""
      cmd = "sensorinfo"
      recv = self.com_send_recv(serial_fh, cmd)
      dd = recv
      if "S/N=" in dd:
        pos1 = dd.find("S/N=")
        sn_str = dd[pos1:]
        pos2 = sn_str.find('=')
        pos3 = sn_str.find('\r')
        self.module_serial_number = sn_str[pos2+2:pos3]
        if DBG_PRINT:
          print(self.module_serial_number)

      time.sleep(0.1)

      cmd = "flmode".format()
      recv = self.com_send_recv(serial_fh, cmd)
      dd = recv
      if "current" in dd:
        pos1 = dd.find("current")
        pos2 = dd[pos1:].find('/')
        pos3 = dd[pos1+pos2+1:].find('\r\n')
        pos4 = dd[pos1+pos2+1:].find('(')
        pos5 = dd[pos1+pos2+1:].find('/')
        if pos4 < 0:
          # current:cdc/30m30f
          self.flmode = dd[pos1+pos2+1:pos1+pos2+1+pos3]
        else:
          # current:0/(30m30f/txall)
          self.flmode = dd[pos1+pos2+1+pos4+1:pos1+pos2+1+pos5]
        if DBG_PRINT:
          print("flmode {0}".format(self.flmode))

      time.sleep(0.1)

      self.firmware_kind = ""
      self.firmware_version = ""
      self.setting_data_version = ""
      self.serial_number = "9999999"
      cmd = "ver".format()
      recv = self.com_send_recv(serial_fh, cmd)
      dd = recv
      if "ver" in dd:
        pos1 = dd.find("dToF")
        pos3 = dd[pos1:].find('Version')
        self.firmware_kind = dd[pos1+5:pos1+pos3-1]
        pos2 = dd[pos1:].find('\r')
        self.firmware_version = dd[pos1+5:pos1+pos2]
        if DBG_PRINT:
          print("ver <{0}>".format(self.firmware_version))

        if "setting" in dd:
          pos1 = dd.find("setting")
          if 0 <= pos1:
            pos2 = dd[pos1:].find('Version')
            if 0 <= pos2:
              pos3 = dd[pos1+pos2:].find('\r\n')
              if 0 <= pos3:
                self.setting_data_version = dd[pos1+pos2:pos1+pos2+pos3]
                if DBG_PRINT:
                  print("{0}".format(self.setting_data_version))

      dd = recv
      if "serial" in dd:
        pos1 = dd.find("serial:")
        pos2 = dd[pos1:].find('\r')
        if 0 <= pos1 and 0 <= pos2:
          self.serial_number = dd[pos1+7:pos1+pos2]
          if DBG_PRINT:
            print("S/N <{0}>".format(self.serial_number))

      self.cdc_status = ""
      self.uart_status = ""
      cmd = "cstatus"
      recv = self.com_send_recv(serial_fh, cmd)
      dd = recv
      # USB SS / HS / FS / Disconnect / Disable
      # UART Disable / Disconnect / 115200bps / 230400bps / 460800bps / 921600bps
      if "cstatus" in dd:
        # not UART Disable / Disconnect
        pos1 = dd.find("UART D")
        if pos1 < 0:
          pos1 = dd.find("UART")
          pos2 = dd[pos1:].find('\r')
          self.uart_status = dd[pos1:pos1+pos2]
          if DBG_PRINT:
            print("<{0}>".format(self.uart_status))

        # not CDC Disable / Disconnect
        pos1 = dd.find("USB D")
        if pos1 < 0:
          pos1 = dd.find("USB")
          pos2 = dd[pos1:].find('\r')
          self.cdc_status = dd[pos1:pos1+pos2]
          if DBG_PRINT:
            print("<{0}>".format(self.cdc_status))
      return self.firmware_version, self.setting_data_version, self.serial_number, self.flmode, self.module_serial_number


  ##@brief instance_method com_get_general_info
  # @details get flshow,sensorinfo,ver,ustatus,cstatus,diag,errinfo
  # @param serial_fh serial communication file handle
  # @return general information strings
  def com_get_general_info(self, serial_fh=None):

      retstr = ""
      cmd = "flshow"
      recv = self.com_send_recv(serial_fh, cmd)
      retstr = retstr + recv + "\n"

      cmd = "sensorinfo"
      recv = self.com_send_recv(serial_fh, cmd)
      retstr = retstr + recv + "\n"

      cmd = "ver"
      recv = self.com_send_recv(serial_fh, cmd)
      retstr = retstr + recv + "\n"

      cmd = "ustatus"
      recv = self.com_send_recv(serial_fh, cmd)
      retstr = retstr + recv + "\n"

      cmd = "cstatus"
      recv = self.com_send_recv(serial_fh, cmd)
      retstr = retstr + recv + "\n"

      cmd = "diag"
      recv = self.com_send_recv(serial_fh, cmd)
      retstr = retstr + recv + "\n"

      cmd = "errinfo"
      recv = self.com_send_recv(serial_fh, cmd)
      retstr = retstr + recv + "\n"

      return retstr


  ##@brief get mpdef raw
  # @details get mpdef from AS-DT1\n
  # @param serial_fh serial communication file handle
  # @return mpdef_raw[576][3] (x,y,s)
  def _com_get_mpdef_ser(self, serial_fh=None):
    count = -1

    inside = np.zeros((24*24,3))

    # clear buffer
    d = serial_fh.read(serial_fh.inWaiting())

    cmd = "mpinfo"
    self.com_send(serial_fh, cmd)
    dd = ""

    # wait "BEGIN MPCD"
    begin_cnt = 0
    for begin_cnt in range(580):
        try:
            d = serial_fh.readline()
        except:
            #print("rx err(mpinfo)")
            serial_fh.close()
            self._ser = None
            time.sleep(3.0)
            self.return_status = "rx err(mpinfo)"
            return inside
        d = d.decode().strip("\r\n")
        pos1 = d.find("BEGIN MPCD")
        if(0 <= pos1):
            count = 0
            break
        if 579 <= begin_cnt:
          #print("rx over")
          self.return_status = "rx over(mpinfo)"
          return inside

    n = 0
    for data_cnt in range(576):
        try:
            d = serial_fh.readline()
        except:
            #print("rx err(mpinfo)")
            serial_fh.close()
            self._ser = None
            time.sleep(3.0)
            self.return_status = "rx err(mpinfo)"
            break
        d = d.decode().strip()
        pos1 = d.find("END")
        if(0 <= pos1):
            count = -1
            #print("unexpected rx err(mpinfo)")
            self.return_status = "unexpected rx err(mpinfo)"
            break

        dd = d.split(",")
        try:
            d1 = int(dd[0])
            d2 = int(dd[1])
            d3 = int(dd[2])
            inside[n] = [d1,d2,d3]
        except:
            sbuf = "mpdef data ng count={0} d:{1}".format(count, d)
            #print(sbuf)
            self.return_status = sbuf
        count = count + 1
        n=n+1

    if count != -1:
      try:
        d = serial_fh.readline()
      except:
        #print("rx err(mpinfo)")
        serial_fh.close()
        self._ser = None
        time.sleep(3.0)
        self.return_status = "rx err(mpinfo)"
        return inside
      d = d.decode().strip()
      if(d.find("END") < 0):
        #print("not END")
        self.return_status = "not END(mpinfo)"

    return inside


  ##@brief convet mpdef raw to mpdef
  # @details Sort mpdef data on presentation order
  # @param mpdef_raw mpinfo raw data
  # @return mpdef[576][4] (x,y,w,h)\n
  # store self.mpdef_xywh
  def _com_conv_mpdef(self, mpdef_raw=None):
    mpdef = np.empty((24*24,4))
    for cnt in range(576):
      # XY to MP
      mp = as_dt1_api_pcd._MPDATATBL_MPXY[cnt]
      [x,y,s] = mpdef_raw[mp]
      [w,h] = as_dt1_api_pcd._MPSIZETBL[int(s)]
      mpdef[cnt] = [y,x,h,w]
    return mpdef


  ##@brief get svminfo raw
  # @details get svminfo\n
  # @param serial_fh serial communication file handle
  # @return svm_raw[576][2] (X/R,Y/R)
  def _com_get_svm_ser(self, serial_fh=None):
    count = -1

    inside = np.zeros((24*24,2), np.float32)

    # clear buffer
    d = serial_fh.read(serial_fh.inWaiting())

    cmd = "svminfo"
    self.com_send(serial_fh, cmd)
    dd = ""

    # wait "BEGIN SVM"
    begin_cnt = 0
    for begin_cnt in range(580):
        try:
            d = serial_fh.readline()
        except:
            #print("rx err(svminfo)")
            serial_fh.close()
            self._ser = None
            time.sleep(3.0)
            self.return_status = "rx err(svminfo)"
            return inside
        d = d.decode().strip("\r\n")
        pos1 = d.find("BEGIN SVM")
        pos2 = d.find("BEGIN SVN")
        if(0 <= pos1) or (0 <= pos2):
            count = 0
            break
        if 579 <= begin_cnt:
          #print("rx over(svminfo)")
          self.return_status = "rx over(svminfo)"
          return inside

    n = 0
    for data_cnt in range(576):
        try:
            d = serial_fh.readline()
        except:
            #print("rx err(svminfo)")
            serial_fh.close()
            self._ser = None
            time.sleep(3.0)
            self.return_status = "rx err(svminfo)"
            break
        d = d.decode().strip()
        pos1 = d.find("END")
        if(0 <= pos1):
            count = -1
            #print("unexpected rx err(svminfo)")
            self.return_status = "unexpected rx err(svminfo)"
            break

        dd = d.split(",")
        try:
            d1 = int(dd[0])
            d2 = int(dd[1])
            # unsigned to signed
            if 0x8000 <= d1:
              d1 = d1 - 0x10000
            if 0x8000 <= d2:
              d2 = d2 - 0x10000
            inside[n] = [float(d1/32768),float(d2/32768)]
        except:
            sbuf = "svm data ng count={0} 0:{1} 1:{2} 2:{3}".format(
              count, dd[0], dd[1])
            #print(sbuf)
            self.return_status = sbuf
        count = count + 1
        n=n+1

    if count != -1:
      try:
        d = serial_fh.readline()
      except:
        #print("rx err(svminfo)")
        serial_fh.close()
        self._ser = None
        time.sleep(3.0)
        self.return_status = "rx err(svminfo)"
        return inside
      d = d.decode().strip()
      if(d.find("END") < 0):
        #print("not END")
        self.return_status = "not END(svminfo)"

    return inside


  ##@brief conver svminfo raw to svminfo
  # @details sort to picture order svminfo from svm_raw
  # @param svminfo
  # @return svm[576][2]\n
  # store self.svm_xy
  def _com_conv_svm(self, svm_raw=None):
    svm = np.zeros((24*24,2), np.float32)
    for cnt in range(576):
      # XY to MP
      mp = as_dt1_api_pcd._MPDATATBL_MPXY[cnt]
      [x,y] = svm_raw[mp]
      svm[cnt] = [x,y]
    return svm


  ##@brief calc R/Z
  # @details caliculate R distance from self.svm_xy
  # @param xy[576][2] (X/R,Y/R)
  # @return svm[576] (R/Z)\n
  # store self.svm_r
  def _com_calc_r(self, xy=None):
    #self.svm_xy[576][2]
    # xx =root(x^2 + y^2)
    # yy = arcsin xx
    # r/z = 1/cos(yy)
    r = np.zeros((24*24), np.float32)
    for data_cnt in range(576):
      dd = pow(xy[data_cnt][0], 2) + pow(xy[data_cnt][1], 2)
      ee = math.asin(math.sqrt(dd))
      ff = 1/math.cos(ee)
      r[data_cnt] = ff
    return r

  ##@brief calc X/R, Y/Z
  # @details calc X/R * R/Z = X/R\n
  # caliculate Y/R * R/Z = Y/R from _svm_xy
  # @param calc_xy
  # @param calc_r
  # @return svm[576][2]\n
  # store self.svm_xy
  def _com_calc_svm_xyz(self, calc_xy, calc_r):
    svm = np.zeros((24*24,2), np.float32)
    for cnt in range(576):
      # X/R to X/Z
      [x,y] = calc_xy[cnt]
      r = calc_r[cnt]
      svm[cnt] = [x*r,y*r]
    return svm

  ##@brief instance_method open com (return serial handle)
  # @details communication port open with COM port(CDC or UART) or serialnumber\n
  # get comunication file handle fh
  # @param port com port
  # @param bitr uart bitrate
  # @param timeout serial timeout
  # @param serial_number AS-DT1 serial number
  # @return serial_fh serial communication file handle
  def com_open_com(self, serial_port="", bitrate=0, timeout=0.2, serial_number=""):

    if serial_port == "" and serial_number == "":
      return None

    if serial_port == "" and serial_number != "":
      cport, uvc = self._apienum.get_port_from_serial_number(serial_number=serial_number)
    else:
      cport = serial_port

    self._bitrate = bitrate

    if self._bitrate != 0:
      self._uartfirm = True
    else:
      self._uartfirm = False

    self._openserial = True

    self._com_number = cport
    try:
      ser = serial.Serial(cport, self._bitrate, timeout = timeout)
      if DBG_PRINT:
        print("open port {0} bitr:{1}".format(cport, self._bitrate))
    except:
      self.return_status = "error open port {0}".format(cport)
      return None

    if(ser == None):
      #print("open port %s Fail" % cport)
      self.return_status = "open port {0} Fail".format(cport)

    if self._uartfirm == True:
      self._com_uart_test(ser)

    # get module info, device info, mpdef, svm
    self.com_get_tofinfo(ser)
    return ser


  ##@brief instance_method set format
  # @details mesursment result format setting
  # @param serial_fh serial communication file handle
  # @param format measurement result format "ascii","binary","binz"
  # @return none
  def com_set_format(self, serial_fh=None, format="ascii", imu=False):
    # set format [ascii/binary/binz] [imu]
    if imu:
      self.use_imu = True
      str_imu = " imu"
    else:
      self.use_imu = False
      str_imu = ""

    if format.find("ascii") or format.find("binary") or format.find("binz"):
      self.cdc_uart_format = format
      cmdstr = "format"
      cmd = "{0} {1}{2}".format(cmdstr, format, str_imu)
      self.com_send(serial_fh, cmd)
      time.sleep(0.1)
      d = serial_fh.read(serial_fh.inWaiting())


  ## @brief instance_method get format
  # @details get format
  # @param serial_fh serial communication file handle
  # @return mode\n
  # get format ascii or binary or binz
  def com_get_format(self, serial_fh=None):

    if self._openserial == False:
      return ""

    cmd = "format"
    recv = self.com_send_recv(serial_fh, cmd)
    dd = recv
    pos1 = dd.find("ascii")
    pos2 = dd.find("binary")
    pos3 = dd.find("binz")
    if 0 <= pos1:
      self.cdc_uart_format = "ascii"
    elif 0 <= pos2:
      self.cdc_uart_format = "binary"
    elif 0 <= pos3:
      self.cdc_uart_format = "binz"
    else:
      self.cdc_uart_format = ""

    pos1 = dd.find("imuon")
    if 0 <= pos1:
      self.use_imu = True
    else:
      self.use_imu = False

    return self.cdc_uart_format


  ##@brief instance_method close com (return non)
  # @details COM Close & Exit Thread
  # @param serial_fh serial communication file handle
  # @return none
  def com_close_com(self, serial_fh=None):
    if(serial_fh != None):
      serial_fh.close()
      serial_fh = None

    self._openserial = False


  ##@brief uart test for UART
  # @details com 16byte align test for uart firmware
  # @param serial_fh serial communication file handle
  # Alignment 16byte packet if UART comunication
  # @return none
  def _com_uart_test(self, serial_fh=None):

    # clear buffer
    d = serial_fh.read(serial_fh.inWaiting())

    for cnt in range(16):
      cmd = "\r"
      serial_fh.write(cmd.encode())
      serial_fh.flush()
      time.sleep(0.1)
      if serial_fh.inWaiting():
        break

    time.sleep(0.5)
    # clear buffer
    d = serial_fh.read(serial_fh.inWaiting())


  ##@brief instance_method command send (return non)
  # @details cmd send only(no recv)
  # @param serial_fh serial communication file handle
  # @param cmmand send command string
  # @return none
  def com_send(self, serial_fh=None, command=None):

    if self._openserial == False:
      return

    # clear buffer
    try:
      d = serial_fh.read(serial_fh.inWaiting())
    except:
      self.return_status = "rx err(send)"
      #print("rx err(send)")

    add = ''
    if self._uartfirm == True:
      len16 = len(command) % 16
      if len16 != 15:
        for cn in range(15 - len16):
          add = add + ' '

    cmd = "{0}{1}\r".format(command, add)
    if self._cmdprint == 1:
      print(cmd.strip())
    try:
      serial_fh.write(cmd.encode())
      serial_fh.flush()
    except:
      self.return_status = "rx err(send)"
      #print("rx err(send)")


  ##@brief instance_method command send & recv (return recv)
  # @details cmd send and recv
  # @param serial_fh serial communication file handle
  # @param cmd send command and recv ascii
  # @return recv data
  def com_send_recv(self, serial_fh=None, command=None):

    if self._openserial == False:
      return

    # clear buffer
    try:
      d = serial_fh.read(serial_fh.inWaiting())
    except:
      self.return_status = "rx err(send_recv)"
      #print("rx err(send_recv)")

    add = ""
    if self._uartfirm == True:
      len16 = len(command) % 16
      if len16 != 15:
        for cn in range(15 - len16):
          add = add + ' '

    cmd = "{0}{1}\r".format(command, add)
    if self._cmdprint == 1:
      print(cmd.strip())
    try:
      serial_fh.write(cmd.encode())
      serial_fh.flush()
    except:
      self.return_status = "rx err(send_recv)"
      #print("rx err(send_recv)")
    recv = ""
    latest = ""
    latest2 = ""
    latest3 = ""

    try:
        while True:
          d = serial_fh.read(1)
          if d:
            dd = d.decode()
            recv += dd
            if latest3 == '\r' and latest2== '\n'and latest== '>'and dd== ' ':
              break
            latest3 = latest2
            latest2 = latest
            latest = dd
          else:
            self.return_status = "rx non(send_recv)"
            #print("rx non(send_recv)")
            break
    except:
        self.return_status = "rx err(send_recv)"
        #print("rx err(send_recv)")

    return recv


  ##@brief instance_method command recv (return recv)
  # @details cmd recv only
  # @param serial_fh serial communication file handle
  # @return recv data
  def com_recv(self, serial_fh=None):

    if self._openserial == False:
      return

    recv = ""
    latest = ""
    latest2 = ""
    latest3 = ""

    try:
        while True:
          d = serial_fh.read(1)
          if d:
            dd = d.decode()
            recv += dd
            if latest3 == '\r' and latest2== '\n'and latest== '>'and dd== ' ':
              break
            latest3 = latest2
            latest2 = latest
            latest = dd
          else:
            self.return_status = "rx non(recv)"
            #print("rx non(recv)")
            break
    except:
        self.return_status = "rx err(recv)"
        #print("rx err(recv)")

    return recv


  ##@brief instance_method single measurement (return non)
  # @details OneTime Measure
  # @param serial_fh serial communication file handle
  # @return none
  def com_single_cap(self, serial_fh=None):
    bak = self._cmdprint
    self._cmdprint = 0
    self.com_send(serial_fh, "t")
    self._cmdprint = bak


  ##@brief instance_method set fsyncp (return non)
  # @details fsync cycle Measure
  # @param serial_fh serial communication file handle
  # @param cycle fsync cycle
  # @return none
  def com_fsync_cap(self, serial_fh=None, cycle=500):
    cmd = "fsync {0}".format(cycle)
    self.com_send(serial_fh, cmd)


  ##@brief instance_method Piont Cloud Capture (return pcd[2][576][3])
  # @details Recv pcd_raw_z, calc X,Y->pcd_raw, pcd_raw->pcd
  # @param serial_fh serial communication file handle
  # @return point cloud with 1st/2nd peak\n
  # imuoff and pcdtime=False : pcd[2][576][3]\n
  # imuoff and pcdtime=True  : pcd[2][576][3],pcd timestamp\n
  # imuon                    : pcd[2][576][3],pcd timestamp,imuraw,imu timestamp\n
  # wait capture pcd and make point cloud
  def com_capture_pcd(self, serial_fh=None, pcdtime=False):
    if self.cdc_uart_format == "ascii":
      # ascii z or z1,z2
      pcd_raw_z, pcd_tm = self.com_data_capture_ser_ascii(serial_fh)
      if self.use_imu:
        imu_raw, imu_tm = self.com_data_capture_imu_asc(serial_fh=serial_fh)
      pcd_raw = self.make_xy_from_z(pcd_raw_z)
      pcd = self.make_pcd_from_raw(pcd_raw)
    elif self.cdc_uart_format == "binary":
      # binary xxxxxyyyyyyzzzzz or xxxxxyyyyyyzzzzzxxxxxyyyyyyzzzzz
      pcd_raw, pcd_tm = self.com_data_capture_ser_xyz_bin(serial_fh)
      if self.use_imu:
        imu_raw, imu_tm = self.com_data_capture_imu_bin(serial_fh=serial_fh)
      pcd = self.make_pcd_from_raw(pcd_raw)
    else:
      # binary zzzzz or zzzzzzzzzz
      pcd_raw_z, pcd_tm = self.com_data_capture_ser_z_bin(serial_fh)
      if self.use_imu:
        imu_raw, imu_tm = self.com_data_capture_imu_bin(serial_fh=serial_fh)
      pcd_raw = self.make_xy_from_z(pcd_raw_z)
      pcd = self.make_pcd_from_raw(pcd_raw)

    if self.use_imu:
      return pcd, pcd_tm, imu_raw, imu_tm
    elif pcdtime:
      return pcd, pcd_tm
    else:
      return pcd


  ##@brief capture pcd_raw(binary format)
  # @details recv XYZ binary data (mode binary 5/6)\n
  # make point cloud with 1st,2nd peak
  # @param serial_fh serial communication file handle
  # @return pcd_raw[2][576][3], timestamp\n
  # format binary
  def com_data_capture_ser_xyz_bin(self, serial_fh=None):
    count = -1
    # prepare pcd_raw[2][576][3]
    pcd_raw = np.zeros((2,24*24,3), np.float32)

    # wait "BEGIN MP"
    begin_cnt = 0
    for begin_cnt in range(1160):
        try:
            dr = serial_fh.readline()
            d = dr.decode().strip()
        except:
            #print("rx err(begin)")
            time.sleep(0.1)
            self.return_status = "rx err(bin begin)"
            return pcd_raw, self.timestamp

        if( 0 <= d.find("tm=")):
            self.timestamp = d
            #print(d)
        if( 0 <= d.find("BEGIN MP")):
            count = 0
            break
        if 1159 <= begin_cnt:
          #print("rx over(begin)")
          self.return_status = "rx over(bin begin)"
          return pcd_raw, self.timestamp

    # flmode 1:20M(576), 2:30MSTD(576), 3:30M15F(576), 4:30M30F(288), 5:40M(576)
    # format binary:binary XYZ 1st 2nd peak
    # XXXXX YYYYY ZZZZZ XXXXX YYYYY ZZZZZ
    # XX XX XY YY YY ZZ ZZ ZX XX XX YY YY YZ ZZ ZZ
    # 15 * 576 = 8640
    if(self.flmode == "30m30f"):
      read_len = 4320
    else:
      read_len = 8640

    dr_cnt = 0
    try:
        if pfsys == 'Windows':
          bmax = 5000
          bcnt = 0
          for dcnt in range(bmax):
            curcnt = serial_fh.inWaiting()
            if curcnt == bcnt:
              time.sleep(0.001)
              continue
            bcnt = curcnt
            if (read_len <= bcnt):
              break

          # Few Data
          if dcnt == bmax:
            if 0 <= bcnt:
              dr = serial_fh.read(bcnt)
            sbuf = "rx err(binz) bcnt:{0}".format(bcnt)
            #print(sbuf)
            time.sleep(0.1)
            self.return_status = sbuf
            return pcd_raw, self.timestamp

        dd = serial_fh.read(read_len)
        dr_cnt = 0
        count = 0
        for dr_cnt in range(0, read_len, 15):
            #print(ds)
            try:
              # XXXXX YYYYY ZZZZZ XXXXX YYYYY ZZZZZ
              # XX XX XY YY YY ZZ ZZ ZX XX XX YY YY YZ ZZ ZZ
              #  0  1  2  3  4  5  6  7  8  9 10 11 12 13 14
              x1 = dd[dr_cnt+0]<<12 | dd[dr_cnt+1]<<4 | dd[dr_cnt+2]>>4
              y1 = (dd[dr_cnt+2]&0x0f)<<16 | dd[dr_cnt+3]<<8 | dd[dr_cnt+4]
              z1 = dd[dr_cnt+5]<<12 | dd[dr_cnt+6]<<4 | dd[dr_cnt+7]>>4
              x2 = (dd[dr_cnt+7]&0x0f)<<16 | dd[dr_cnt+8]<<8 | dd[dr_cnt+9]
              y2 = dd[dr_cnt+10]<<12 | dd[dr_cnt+11]<<4 | dd[dr_cnt+12]>>4
              z2 = (dd[dr_cnt+12]&0x0f)<<16 | dd[dr_cnt+13]<<8 | dd[dr_cnt+14]
              if x1 & 0x80000:
                x1 = 0 - (0x100000 - x1)
              if y1 & 0x80000:
                y1 = 0 - (0x100000 - y1)
              if x2 & 0x80000:
                x2 = 0 - (0x100000 - x2)
              if y2 & 0x80000:
                y2 = 0 - (0x100000 - y2)

              pcd_raw[0][count] = [float(x1/4), float(y1/4), float(z1/4)]
              pcd_raw[1][count] = [float(x2/4), float(y2/4), float(z2/4)]
              count += 1

            except:
              sbuf = "bin data ng count={0} 0:{1} 1:{2} 2:{3} 3:{4} 4:{5} 5:{6}".format(
                count, x1, y1, z1, x2, y2, z2)
              #print(sbuf)
              self.return_status = sbuf
    except:
        sbuf = "rx err(bin) cnt:{0}".format(dr_cnt)
        #print(sbuf)
        time.sleep(0.1)
        self.return_status = sbuf
        return pcd_raw, self.timestamp

    if count != -1:
      try:
        dr = serial_fh.readline()
        d = dr.decode().strip()
      except:
        #print("rx err(xyzbin end)")
        time.sleep(0.1)
        self.return_status = "rx err(bin end)"
        return pcd_raw, self.timestamp

      if( d.find("END") < 0):
        #print("not END(xyzbin)")
        self.return_status = "not END(bin)"

    return pcd_raw, self.timestamp


  ##@brief capture pcd_raw_z (ascii format)
  # @details recv Z ascii data (mode 0/1)
  # @param serial_fh serial communication file handle
  # @return pcd_raw_z[576][2], timestamp\n
  # format ascii
  def com_data_capture_ser_ascii(self, serial_fh=None):
    count = -1
    # prepare pcd_raw_z[2][576][3]
    pcd_raw_z = np.zeros((2,24*24,3), np.float32)
    # wait "BEGIN MP"
    begin_cnt = 0
    for begin_cnt in range(580):
        try:
            dr = serial_fh.readline()
            d = dr.decode().strip()
        except:
            #print("rx err(ascii begin)")
            time.sleep(3.0)
            self.return_status = "rx err(ascii begin)"
            return pcd_raw_z, self.timestamp

        if( 0 <= d.find("tm=")):
            self.timestamp = d
            #print(d)
        if( 0 <= d.find("BEGIN MP")):
            count = 0
            break
        if 579 <= begin_cnt:
          #print("rx over(ascii tof)")
          self.return_status = "rx over(ascii)"
          return pcd_raw_z, self.timestamp

    # flmode 1:20M(576), 2:30MSTD(576), 3:30M15F(576), 4:30M30F(288), 5:40M(576)
    # format ascii:1st peak
    # 65535.50\r\n
    # 10 * 576 = 5760
    if(self.flmode == "30m30f"):
      read_len = 2880
    else:
      read_len = 5760

    try:
        if pfsys == 'Windows':
          bmax = 4000
          bcnt = 0
          for dcnt in range(bmax):
            curcnt = serial_fh.inWaiting()
            if curcnt == bcnt:
              time.sleep(0.001)
              continue
            bcnt = curcnt
            if (read_len <= bcnt):
              break

          # Few Data
          if dcnt == bmax:
            if 0 <= bcnt:
              dr = serial_fh.read(bcnt)
            sbuf = "rx err(binz) bcnt:{0}".format(bcnt)
            #print(sbuf)
            time.sleep(0.1)
            self.return_status = sbuf
            return pcd_raw_z, self.timestamp

        dr = serial_fh.read(read_len)
        d = dr.decode().split("\r\n")
        count = 0
        for data_cnt in d:
          ds = data_cnt.strip()
          if(ds == ""):
            break
          elif(ds == "END"):
            #print("rx illegal(ascii END)")
            self.return_status = "rx illegal(ascii END)"
            break
          else:
#            print(ds)
            dd = ds

            try:
              d1 = float(dd)
              pcd_raw_z[0][count][2] = d1
              count += 1
            except:
              sbuf = "ascii data ng count={0} {1}".format(count, dd)
              #print(sbuf)
              self.return_status = sbuf
    except:
        #print("rx err(ascii)")
        time.sleep(0.1)
        self.return_status = "rx err(ascii)"
        return pcd_raw_z, self.timestamp

    if count != -1:
      try:
        dr = serial_fh.readline()
        d = dr.decode().strip()
      except:
        #print("rx err(ascii end)")
        time.sleep(0.1)
        self.return_status = "rx err(ascii end)"
        return pcd_raw_z, self.timestamp

      if( d.find("END") < 0):
        sbuf = "not END(ascii)"
        #print(sbuf)
        self.return_status = sbuf

    return pcd_raw_z, self.timestamp



  ##@brief capture pcd_raw_z (binz format)
  # @details recv Z binary (mode 6/7)
  # @param serial_fh serial communication file handle
  # @return pcd_raw_z[576][2], timestamp\n
  # format binz
  def com_data_capture_ser_z_bin(self, serial_fh=None):
    count = -1
    # prepare pcd_raw_z[2][576][3]
    pcd_raw_z = np.zeros((2,24*24,3), np.float32)

    # wait "BEGIN MP"
    begin_cnt = 0
    for begin_cnt in range(580):
        try:
            dr = serial_fh.readline()
            d = dr.decode().strip()
        except:
            #print("rx err(binz begin)")
            time.sleep(0.1)
            self.return_status = "rx err(binz begin)"
            return pcd_raw_z, self.timestamp

        if( 0 <= d.find("tm=")):
            self.timestamp = d
        if( 0 <= d.find("BEGIN MP")):
            count = 0
            break
        if 579 <= begin_cnt:
          #print("rx over(binz begin)")
          self.return_status = "rx over(binz begin)"
          return pcd_raw_z, self.timestamp

    # flmode 1:20M(576), 2:30MSTD(576), 3:30M15F(576), 4:30M30F(288), 5:40M(576)
    # format binz:1st peak
    # ZZZZZ  ZZZZZ
    # ZZ ZZ ZZ ZZ ZZ
    # 5 * 576 /2 = 1440
    if(self.flmode == "30m30f"):
      read_len = 720
    else:
      read_len = 1440

    dr_cnt = 0
    try:
        if pfsys == 'Windows':
          bmax = 1000
          bcnt = 0
          for dcnt in range(bmax):
            curcnt = serial_fh.inWaiting()
            if curcnt == bcnt:
              time.sleep(0.001)
              continue
            bcnt = curcnt
            if (read_len <= bcnt):
              break

          # Few Data
          if dcnt == bmax:
            if 0 <= bcnt:
              dr = serial_fh.read(bcnt)
            sbuf = "rx err(binz) bcnt:{0}".format(bcnt)
            #print(sbuf)
            time.sleep(0.1)
            self.return_status = sbuf
            return pcd_raw_z, self.timestamp

        dr = serial_fh.read(read_len)
        dd = dr
        dr_cnt = 0
        count = 0
        for dr_cnt in range(0, read_len, 5):
            #print(ds)
            try:
              # ZZZZZ  ZZZZZ
              # ZZ ZZ ZZ ZZ ZZ
              #  0  1  2  3  4
              z1 = dd[dr_cnt+0]<<12 | dd[dr_cnt+1]<<4 | dd[dr_cnt+2]>>4
              z2 = (dd[dr_cnt+2]&0x0f)<<16 | dd[dr_cnt+3]<<8 | dd[dr_cnt+4]

              pcd_raw_z[0][count][2] = float(z1/4)
              pcd_raw_z[0][count+1][2] = float(z2/4)
              count += 2

            except:
              sbuf = "binz data ng count={0} 0:{1} 1:{2}".format(count, z1, z2)
              #print(sbuf)
              self.return_status = sbuf
    except:
        sbuf = "rx err(binz) cnt:{0}".format(dr_cnt)
        #print(sbuf)
        time.sleep(0.1)
        self.return_status = sbuf
        return pcd_raw_z, self.timestamp

    if count != -1:
      try:
        dr = serial_fh.readline()
        d = dr.decode().strip()
      except:
        #print("rx err(binz end)")
        time.sleep(0.1)
        self.return_status = "rx err(binz end)"
        return pcd_raw_z, self.timestamp

      if( d.find("END") < 0):
        #print("not END(binz)")
        self.return_status = "not END(binz)"

    return pcd_raw_z, self.timestamp


  ##@brief capture imu_bin(binary format)
  # @details recv imu data\n
  # make imu raw
  # @param serial_fh serial communication file handle
  # @return bytearray[], tmts\n
  # format binary imu
  # BEGIN IMU
  # b'6C1FF90085FFB8FFB0000E0027320883
  # b'681FF40079FF9EFFAB00140020323A4A
  # END
  # tm=17514 ts=0
  def com_data_capture_imu_bin(self, serial_fh=None):
    # empty array 
    barray = bytearray()
    imu_timestamp = ""
    count = 0
    # wait "BEGIN IMU"
    for begin_cnt in range(2):
      dr = serial_fh.readline().decode().strip()
      if( 0 <= dr.find("BEGIN IMU")):
        break
    if begin_cnt == 2:
      return barray, imu_timestamp

    begin_cnt = 0
    for begin_cnt in range(150):
        try:
            dr = serial_fh.read(5)
            # if "END" then break loop
            if dr[0] == 0x45 and dr[1] == 0x4E and dr[2] == 0x44:
              dr = serial_fh.readline()
              d = dr.decode().strip()
              if( 0 <= d.find("tm=")):
                imu_timestamp = d
                #print(imu_timestamp)
                break
            else:
              dr2 = serial_fh.read(11)
              dr3 = dr + dr2
              for aa in range(16):
                hl = int.from_bytes(dr3[aa:aa+1], byteorder='big')
                barray.append(hl)
              #sbuf = "cnt:{0} {1}".format(count, barray[count])
              #print(sbuf)
              count += 1

        except:
            print("rx err(imu bin)")
            #time.sleep(0.1)
            self.return_status = "rx err(bin begin)"
            return barray, imu_timestamp

    return barray, imu_timestamp


  ##@brief capture imu_asc(ascii format)
  # @details recv imu data\n
  # make point cloud with 1st,2nd peak
  # @param serial_fh serial communication file handle
  # @return bytearray[], tmts\n
  # format ascii imu
  # BEGIN IMU
  # 6C1FF90085FFB8FFB0000E0027320883
  # 681FF40079FF9EFFAB00140020323A4A
  # END
  # tm=17514 ts=0
  def com_data_capture_imu_asc(self, serial_fh=None):
    # empty array 
    barray = bytearray()
    imu_timestamp = ""
    count = 0
    # wait "BEGIN IMU"
    for begin_cnt in range(2):
      dr = serial_fh.readline().decode().strip()
      if( 0 <= dr.find("BEGIN IMU")):
        break
    if begin_cnt == 2:
      return barray, imu_timestamp

    begin_cnt = 0
    for begin_cnt in range(150):
        try:
            dr = serial_fh.readline()
            d = dr.decode().strip()
        except:
            #print("rx err(begin)")
            time.sleep(0.1)
            self.return_status = "rx err(bin begin)"
            #return pcd_raw, imu_timestamp
            return barray, imu_timestamp

        if( 0 <= d.find("tm=")):
            imu_timestamp = d
            #print(d)
            break
        elif( 0 <= d.find("END")):
            continue
        else:
            for aa in range(16):
              hl = int.from_bytes(bytes.fromhex(d[aa*2:aa*2+2]), 'big')
              barray.append(hl)
            #sbuf = "cnt:{0} {1} {2}".format(count, d, barray[count])
            #print(sbuf)
            count += 1

        if 150 <= begin_cnt:
          print("rx err(imu asc)")
          self.return_status = "rx over(bin begin)"
          return barray, imu_timestamp

    return barray, imu_timestamp


  ##@brief instance_method rotation_xyz (return rotated pcd)
  # @details rotate point cloud
  # @param pcd,x,y,z(degree)
  # @return pcd
  def rotation_xyz(self, point_cloud=None, theta_x=0, theta_y=0, theta_z=0):
    theta_x = math.radians(theta_x)
    theta_y = math.radians(theta_y)
    theta_z = math.radians(theta_z)
    rot_x = np.array([[ 1,                 0,                  0],
                      [ 0, math.cos(theta_x), -math.sin(theta_x)],
                      [ 0, math.sin(theta_x),  math.cos(theta_x)]])

    rot_y = np.array([[ math.cos(theta_y), 0,  math.sin(theta_y)],
                      [                 0, 1,                  0],
                      [-math.sin(theta_y), 0, math.cos(theta_y)]])

    rot_z = np.array([[ math.cos(theta_z), -math.sin(theta_z), 0],
                      [ math.sin(theta_z),  math.cos(theta_z), 0],
                      [                 0,                  0, 1]])

    rot_matrix = rot_z.dot(rot_y.dot(rot_x))
    r = point_cloud @ rot_matrix
    return r


  ##@brief instance_method make_pcd 
  # @details make point croud data from pcd_raw\n
  # convert unit mm to m
  # @param pcd_raw AS-DT1 raw data
  # @return pcd576[2][576][3](unit m)
  def make_pcd_from_raw(self, pcd_raw=None):
    pcd = np.zeros((2,24*24,3), np.float32)

    thrMin = self._range_min
    thrMax = self._range_max
    for cnt in range(24*24):
      # tx order to picture order
      mp = self._xyDataTbl[cnt]
      [x1,y1,z1] = pcd_raw[1][mp]

      pcd[1][cnt] = [float(x1),float(y1),float(z1)]

      [x,y,z] = pcd_raw[0][mp]
      if abs(z) < thrMin or thrMax <= abs(z):
        if abs(z1) < thrMin or thrMax <= abs(z1):
          # ignore both z and z1
          x = 0
          y = 0
          z = 0
        else:
          # z is invalid, z1 is valid
          x = x1
          y = y1
          z = z1

      pcd[0][cnt] = [float(x),float(y),float(z)]

    return pcd / 1000


  ##@brief instance_method make_xy_from_z (return pcd[2][576][3])
  # @details calc pcd_raw_z to pcd_raw\n
  # Calculate X,Y data from Z distance(unit mm) by self.svm_xyz
  # @param pcd_raw_z[2][576][3] (Z only unit mm)
  # @return pcd_raw[2][576][3]
  def make_xy_from_z(self, pcd_raw_z=None):
    # pcd_raw_z[2][576][3]
    for cnt in range(24*24):
      # tx order to picture order
      tx = self._xyDataTbl[cnt]
      # svm == mp order
      # 1st peak
      z1 = pcd_raw_z[0][tx][2]
      x1 = z1 * self.svm_xyz[cnt][0]
      y1 = z1 * self.svm_xyz[cnt][1]
      # 2nd peak
      z2 = pcd_raw_z[1][tx][2]
      x2 = z2 * self.svm_xyz[cnt][0]
      y2 = z2 * self.svm_xyz[cnt][1]
      pcd_raw_z[0][tx][0] = x1
      pcd_raw_z[0][tx][1] = y1
      pcd_raw_z[1][tx][0] = x2
      pcd_raw_z[1][tx][1] = y2
    return pcd_raw_z



  ##@brief instance_method getMp
  # @details get mpdef x,y,w,h
  # @param mp
  # @return [x,y,w,h]\n
  # mpxy address x,y and  macro pixel size w,h
  def getMp(self,mp_num=None):
    # MP to XYWH 
    [x,y,w,h] = self.mpdef_xywh[mp_num]
    return [x,y,w,h]


  ##@brief instance_method get mpxydef
  # @details read mpdef from AS-DT1\n
  # sort mp oreder
  # store mpde_xywhf[576][4] (x,y,w,h)
  # @param serial_fh serial communication file handle
  # @return mpdef_xywh[576][4]
  def get_mpxydef(self, serial_fh):
      # read mpdef
      ## mpdef raw data
      self._mpdef_raw = self._com_get_mpdef_ser(serial_fh)
      
      ## mpdef table\n
      # mpdef_xywh[576][4] (x,y,w,h)
      self.mpdef_xywh = self._com_conv_mpdef(self._mpdef_raw)

      return self.mpdef_xywh

  ##@brief instance_method get svm_xyz
  # @details read svminfo raw from AS-DT1
  # sort mp oerder \n
  # make X/Z,Y/Z table from svminfo raw
  # @param serial_fh serial communication file handle
  # @return svm_xy[576][2] (X/Z,Y/Z)
  def get_svm_xyz(self, serial_fh):

      ## svm raw data
      self._svm_raw = self._com_get_svm_ser(serial_fh)

      ## svm xy data
      self._svm_xy = self._com_conv_svm(self._svm_raw)

      ## R/Z table
      self._svm_r = self._com_calc_r(self._svm_xy)

      ## svm_xyz[576][2] (X/Z,Y/Z)
      self.svm_xyz = self._com_calc_svm_xyz(self._svm_xy, self._svm_r)

      return self.svm_xyz

# @cond TEST
##  unit test capture average and error find aging
if __name__ == "__main__":

    # as_dt1_api_pcd.py [com port]
    if len(sys.argv) == 2:
      usb = sys.argv[1]
      uart=""
      bitr = 0
    else:
      usb = ""
      uart=""
      bitr = 0

    if usb != "":
      print("com:{0}".format(usb))
      kind = 1
      com = usb
    else:
      print("illegal")
      sys.exit()

    c = as_dt1_api_pcd()

    print("----open com test----")
    fh = c.com_open_com(serial_port=com, bitrate=bitr, timeout=1.0)
    if fh == None:
      print("cannot open com port")
      sys.exit()
    c.com_close_com(serial_fh=fh)

    print("----change flstart----")
    ret, snum = c.com_change_flstart(firmware_kind=kind, cdc_port=usb, uart_port=uart, uart_bitrate=bitr)
    print("fw:{0} s/n:{1}".format(ret, snum))
    if not(ret == "CDC" or ret == "Uart"):
      print("flstart error")
      sys.exit()

    # wait until initialize
    time.sleep(8)

    print("----open com----")
    fh = c.com_open_com(serial_port=com, bitrate=bitr, timeout=1.0)
    if fh == None:
      print("cannot open com port")
      sys.exit()

    # set fsync 0
    c.com_fsync_cap(serial_fh=fh, cycle=0)

    print("----change flmode----")
    # flmode change
    print("change flmode 30mstd")
    ret = c.com_change_flmode(serial_fh=fh, flmode="30mstd")
    if ret:
      time.sleep(8)
    fh = c.com_open_com(serial_port=com, bitrate=bitr, timeout=1.0)
    if fh == None:
      print("cannot open com port")
      sys.exit()

    print("----set format ascii----")
    # set format ascii
    c.com_set_format(serial_fh=fh, format="ascii")
    fmt = c.com_get_format(serial_fh=fh)
    print("format:{0}".format(fmt))
    if fmt != "ascii":
      print("format error")
      sys.exit()


    fver, sver, ser, md, mser = c.com_get_tofinfo(serial_fh=fh)
    # self.firmware_version, self.setting_data_version
    # self.serial_number, self.flmode, self.module_serial_number
    print("----get tofinfo-------")
    sbuf = " firmware:{0}\n setting:{1}\n serialnum:{2}\n mode:{3}\n module:{4}".format(
      fver, sver, ser, md, mser)
    print(sbuf)

    time.sleep(0.5)
    print("----mpxy----")
    mpdef_xywh = c.get_mpxydef(serial_fh=fh)
    print("mpdef:{0}".format(mpdef_xywh[0]))

    # get mp and x,y,w,h
    x,y,w,h = c.getMp(mp_num=0)
    sbuf = "mp0:{0} {1} {2} {3}".format(int(x),int(y),int(w),int(h))
    print(sbuf)

    print("----svm----")
    svm_xyz = c.get_svm_xyz(serial_fh=fh)
    print("svm:{0}".format(svm_xyz[0]))


    print("----send_recv----")
    # check send_recv
    recv = c.com_send_recv(serial_fh=fh, command="ver")
    pos1 = recv.find("setting")
    if 0 <= pos1:
      print(recv[0:pos1-1])
    else:
      print(recv)
    time.sleep(0.5)

    print("----send,recv----")
    # check send,recv
    c.com_send(serial_fh=fh, command="ver")
    recv = c.com_recv(serial_fh=fh)
    pos1 = recv.find("setting")
    if 0 <= pos1:
      print(recv[0:pos1-1])
    else:
      print(recv)
    time.sleep(0.5)


    recv = c.com_get_general_info(serial_fh=fh)
    print("----general info-------")
    print(recv)
    pos1 = recv.find("flstart cdc")
    pos2 = recv.find("flstart extuart")
    if 0 <= pos1 or 0 <= pos2:
      print("----format ascii----")
      print("----pcd raw----")
      c.com_single_cap(serial_fh=fh)
      time.sleep(0.1)
      d = fh.read(fh.inWaiting())
      dd = d.decode()
      ds = dd.split("\r\n")
      for cnt in range(8):
        print(ds[cnt])
      print(".......")

      c.com_fsync_cap(serial_fh=fh, cycle=500)
      poi = c.com_capture_pcd(serial_fh=fh)
      r_poi = c.rotation_xyz(point_cloud=poi, theta_x=0, theta_y=0, theta_z=90)
      print("----org pcd----")
      print(poi[0][0:4])
      print("----rotate(z90) pcd----")
      print(r_poi[0][0:4])
      c.com_fsync_cap(serial_fh=fh, cycle=0)
      time.sleep(1.0)

      print("----set format ascii imu----")
      # set format ascii imu
      c.com_set_format(serial_fh=fh, format="ascii", imu=True)
      c.com_single_cap(serial_fh=fh)
      poi, poi_tm, imu, imu_tm = c.com_capture_pcd(serial_fh=fh)
      print("----pcd----")
      print(poi_tm)
      print(poi[0][0:4])
      print("----imu----")
      imu_line = int(len(imu)/16)
      print("num imu:{0}".format(imu_line))
      if 6 < int(imu_line):
        print(imu[(imu_line-6)*16:(imu_line-5)*16].hex(' '))
        print(imu[(imu_line-5)*16:(imu_line-4)*16].hex(' '))
        print(imu[(imu_line-4)*16:(imu_line-3)*16].hex(' '))
        print(imu[(imu_line-3)*16:(imu_line-2)*16].hex(' '))
        print(imu[(imu_line-2)*16:(imu_line-1)*16].hex(' '))
        print(imu[(imu_line-1)*16:].hex(' '))
      else:
        print(imu)
      print(imu_tm)

      print("----set format binary imu ----")
      # set format binary
      c.com_set_format(serial_fh=fh, format="binary", imu=True)
      fmt = c.com_get_format(serial_fh=fh)
      print("format:{0}".format(fmt))
      if fmt != "binary":
        print("format error")
        sys.exit()

      c.com_single_cap(serial_fh=fh)
      poi, poi_tm, imu, imu_tm = c.com_capture_pcd(serial_fh=fh)
      print("----pcd----")
      print(poi_tm)
      print(poi[0][0:4])
      print("----imu----")
      imu_line = int(len(imu)/16)
      print("num imu:{0}".format(imu_line))
      if 6 < int(imu_line):
        print(imu[(imu_line-6)*16:(imu_line-5)*16].hex(' '))
        print(imu[(imu_line-5)*16:(imu_line-4)*16].hex(' '))
        print(imu[(imu_line-4)*16:(imu_line-3)*16].hex(' '))
        print(imu[(imu_line-3)*16:(imu_line-2)*16].hex(' '))
        print(imu[(imu_line-2)*16:(imu_line-1)*16].hex(' '))
        print(imu[(imu_line-1)*16:].hex(' '))
      else:
        print(imu)
      print(imu_tm)

      print("----set format binz----")
      # set format binary
      c.com_set_format(serial_fh=fh, format="binz")
      fmt = c.com_get_format(serial_fh=fh)
      print("format:{0}".format(fmt))
      if fmt != "binz":
        print("format error")
        sys.exit()

      c.com_single_cap(serial_fh=fh)
      poi, poi_tm = c.com_capture_pcd(serial_fh=fh, pcdtime=True)
      print("----pcd----")
      print(poi_tm)
      print(poi[0][0:4])

    else:
      print("not cdc/exurat")

    c.com_close_com(serial_fh=fh)

    print("finish")
#@endcond


