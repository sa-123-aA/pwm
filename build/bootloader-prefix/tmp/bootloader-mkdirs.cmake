# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/spike/esp/esp-idf/components/bootloader/subproject"
  "/home/spike/esp/eth_pwm_control _active/build/bootloader"
  "/home/spike/esp/eth_pwm_control _active/build/bootloader-prefix"
  "/home/spike/esp/eth_pwm_control _active/build/bootloader-prefix/tmp"
  "/home/spike/esp/eth_pwm_control _active/build/bootloader-prefix/src/bootloader-stamp"
  "/home/spike/esp/eth_pwm_control _active/build/bootloader-prefix/src"
  "/home/spike/esp/eth_pwm_control _active/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/spike/esp/eth_pwm_control _active/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/spike/esp/eth_pwm_control _active/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
