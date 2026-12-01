# Readme

[English](README.md) | TIẾNG VIỆT

## Giới thiệu

Mybipedal là robot hai chân mã nguồn mở, thiết kế dạng module, có 10 bậc tự do (5 bậc mỗi chân), điều khiển dáng đi bằng học tăng cường (reinforcement learning).
Phần mềm dựa trên stack mã nguồn mở [X1](https://github.com/AgibotTech/agibot_x1_infer) của AgiBot và dùng [AimRT](https://aimrt.org/) làm middleware. Mình tự nghiên cứu, thử nghiệm và viết lại tầng phần cứng để chạy trên robot của mình, tự thiết kế 3D phần vỏ và lắp ráp từ linh kiện phổ thông bán sẵn trên thị trường: IMU DM-IMU-L1, động cơ Robstride, bộ chuyển USB2CAN và màn hình OLED hiển thị trạng thái.
Repo này chứa phần mềm của robot: suy luận mô hình, driver phần cứng và mô phỏng.

Hướng dẫn chi tiết về framework `AimRT` có tại [trang chủ AimRT](https://aimrt.org/).

### Realife Hardware deploy

![mybipedal](doc/Mybipedal.jpg)
![walk1](doc/gifs/01_walk1.gif)
![turn1](doc/gifs/02_turn1.gif)
![moveside](doc/gifs/03_walkside.gif)
![walk2](doc/gifs/04_walk2.gif)

### Mujuco deploy (Hardware simulation)
![mybipeda](doc/gifs/05_idle.gif)

## Sơ đồ kiến trúc phần mềm

![sw_arch](doc/sw_arch.png)

Mô tả chi tiết từng module xem tại [Hướng dẫn phát triển](doc/tutorials.md).

## Cấu trúc thư mục

```bash
src/
├── protocols/my_ros2_proto/     # Định nghĩa msg/srv ROS 2 (JointCommand, JoyStickData)
├── module/
│   ├── joint_driver_module/     # CAN bus → động cơ Robstride, chuyển đổi truyền động
│   ├── joy_stick_module/        # Tay cầm SDL2 + bộ giới hạn vận tốc QP (qpOASES)
│   ├── control_module/          # RL + PD + máy trạng thái, suy luận ONNX, ước lượng IMU
│   ├── oled_module/             # Hiển thị log và trạng thái lên OLED để debug trực quan
│   ├── imu_module/              # Driver DM IMU L1 (serial, 921600 baud)
│   └── sim_module/              # Mô phỏng vật lý MuJoCo + render GLFW
├── pkg/pkg1/                    # Điểm vào package, đăng ký tất cả module
└── install/linux/bin/           # File cấu hình YAML + script chạy
    ├── run.sh                   # Chạy trên robot thật
    └── run_sim.sh               # Chạy mô phỏng
```

## Hướng dẫn chạy

### Chuẩn bị

- Cài [GCC-13](https://www.gnu.org/software/gcc/gcc-13/).

- Cài [cmake](https://cmake.org/download/) (phiên bản 3.26 trở lên).

- Cài [ONNX Runtime](https://github.com/microsoft/onnxruntime) cho kiến trúc Intel x86.

```bash
sudo apt update
sudo apt install -y build-essential cmake git libprotobuf-dev protobuf-compiler

git clone --recursive https://github.com/microsoft/onnxruntime

cd onnxruntime
./build.sh --config Release --build_shared_lib --parallel

cd build/Linux/Release/
sudo make install
```
- Cài [ONNX Runtime](https://github.com/microsoft/onnxruntime) cho kiến trúc Arm64.

```bash
git clone --recursive -b v1.19.2 https://github.com/microsoft/onnxruntime
cd ~/onnxruntime
sed -i 's/be8be39fdbc6e60e94fa7870b280707069b5b81a/32b145f525a8308d7ab1c09388b2e288312d8eba/' cmake/deps.txt
./build.sh --config Release --build_shared_lib --parallel 2 \
  --skip_tests \
  --cmake_extra_defines CMAKE_POLICY_VERSION_MINIMUM=3.5 onnxruntime_BUILD_UNIT_TESTS=OFF
# Copy vào thư mục thư viện bên thứ ba của Mybipedal
cd ~/Mybipedal/src/module/control_module/third_party/lib
cp ~/onnxruntime/build/Linux/Release/libonnxruntime.so.1.19.2 .
cp ~/onnxruntime/build/Linux/Release/libonnxruntime_providers_shared.so .

ln -sf libonnxruntime.so.1.19.2 libonnxruntime.so.1
ln -sf libonnxruntime.so.1 libonnxruntime.so
```
- Cài `ROS2 Humble` và thiết lập biến môi trường. Hướng dẫn chi tiết tại [trang chủ ROS2](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html).

- Cài thư viện cho môi trường mô phỏng.

```bash
sudo apt install jstest-gtk libglfw3-dev libdart-external-lodepng-dev
```

- Cài [bản vá realtime kernel](https://wiki.linuxfoundation.org/realtime/start) cho Linux nếu cần chạy trên robot thật.

*Tải các thư viện phụ thuộc của AimRT từ nguồn mặc định có thể rất chậm hoặc thất bại. Vì vậy file `url_gitee.bashrc` cung cấp biến môi trường `DOWNLOAD_FLAGS` để tải từ nguồn Gitee. Chỉ cần source `url_gitee.bashrc` trước khi chạy `build.sh` và truyền biến này vào.*

Sau khi hoàn tất các bước trên, chạy các lệnh sau:

```bash
source /opt/ros/humble/setup.bash
source url_gitee.bashrc

# Build
./build.sh $DOWNLOAD_FLAGS

# Test
./test.sh $DOWNLOAD_FLAGS

# Tuỳ chỉnh tham số cmake:
cmake -B build -DCMAKE_BUILD_TYPE=Release \
  -DMYBIPEDAL_DEPLOY_BUILD_TESTS=ON \
  -DMYBIPEDAL_DEPLOY_SIMULATION=ON
cmake --build build --config Release --target install --parallel "$(nproc)"

# Build lại một module (sau khi sửa module đó):
cmake --build build --target pkg1  # build lại libpkg1.so
cmake --build build --target install  # copy vào build/bin
```

### Chạy mô phỏng

Cắm USB receiver của tay cầm trước khi chạy.

```bash
cd build/
./run_sim.sh
```

### Chạy trên robot thật

```bash
# Chế độ phần cứng (cần CAN bus + phần cứng)
cd build/
./run.sh
# Nếu ./run.sh không chạy được trên Radxa 5B+, thử:
sudo LD_LIBRARY_PATH=/opt/ros/humble/lib ./run.sh

```

### Điều khiển bằng tay cầm

Cách điều khiển chi tiết xem tại [Module tay cầm](doc/Joy_stick_module/joy_stick_module.md).

## Giấy phép

Mã nguồn trong dự án này chạy trên framework [AimRT](https://aimrt.org/). Đây là code nghiên cứu, thay đổi thường xuyên và không đảm bảo phù hợp cho mọi mục đích cụ thể. Mã nguồn được phát hành theo giấy phép [MULAN](https://spdx.org/licenses/MulanPSL-2.0.html).

## Lưu ý quan trọng

- **Yêu cầu C++20**, `build.sh` bắt buộc dùng GCC 13 (CC=/usr/bin/gcc-13)
- Tham số module (gain, giới hạn, cấu hình máy trạng thái) nằm trong file YAML, không hardcode
- Thư viện bên thứ ba đi kèm (ONNX Runtime, MuJoCo, qpOASES, DM IMU, Robstride) nằm trong `control_module/third_party/`, `sim_module/third_party/`, `joy_stick_module/third_party/`, `joint_driver_module/robstride_controller/`, `imu_module/dm_imu_l1/`
