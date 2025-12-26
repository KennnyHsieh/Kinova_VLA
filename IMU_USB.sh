#!/bin/bash
# 使用者登入密碼 
PASSWORD=meb03b

# xsens_mti_driver 設定
echo "Setting xsens_mti_driver"
ls -l /dev/ttyUSB0
groups
echo $PASSWORD | sudo -S usermod -G dialout -a $USER 
newgrp dialout
echo "...done"
