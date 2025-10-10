# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "C:/Users/Hugo/esp/v5.5-rc1/esp-idf/components/bootloader/subproject")
  file(MAKE_DIRECTORY "C:/Users/Hugo/esp/v5.5-rc1/esp-idf/components/bootloader/subproject")
endif()
file(MAKE_DIRECTORY
  "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader"
  "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader-prefix"
  "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader-prefix/tmp"
  "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader-prefix/src/bootloader-stamp"
  "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader-prefix/src"
  "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "C:/Users/Hugo/PROJECTS_ESP32/DW3000_ESP32_TWR_MAKERFAB/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
