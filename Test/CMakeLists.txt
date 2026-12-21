# 测试工程统一入口。
#
# 这里的每个子目录都是一个独立的可执行固件，用来在没有整机的情况下
# 单独验证一块硬件/一个驱动。默认不参与主固件构建，需要显式打开：
#
#   cmake -S . -B build/Test-Fdcan -DBR_BUILD_TESTS=ON \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
#   cmake --build build/Test-Fdcan --target br_fdcan_bringup
#
# 测试代码只允许放在 Test/ 下，不要修改 User/，也不要往 Core/ 的
# 非 USER CODE 段里写东西。

add_subdirectory(FdcanBringup)
