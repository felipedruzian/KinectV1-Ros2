# Kinect.V1 integration with ROS2 -- Sep-2025

## Fork Talus-Droid — ROS 2 Jazzy

A branch durável `ros2-jazzy-talus` deste fork mantém a adaptação usada pelo
Talus-Droid em Raspberry Pi 4, Ubuntu Server 24.04 e ROS 2 Jazzy. O repositório
`talus-droid` consome este driver como dependência externa por
`talus-droid.repos`; correções do driver devem ser integradas aqui e depois
fixadas por SHA no projeto do robô.

O fluxo principal usa o nó unificado:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select kinect_ros2
source install/setup.bash
ros2 run kinect_ros2 kinect_ros2_node --disable-pointcloud
```

### Configuração dos streams

O nó lê estas variáveis de ambiente antes de abrir o dispositivo:

| Variável | Valores | Padrão | Finalidade |
| --- | --- | --- | --- |
| `TALUS_KINECT_STREAM_MODE` | `rgbd`, `rgb-only`, `video-only`, `depth-only` | `rgbd` | escolhe os streams ativos |
| `TALUS_KINECT_STREAM_START_ORDER` | `depth-first`, `video-first` | `depth-first` | define a ordem de abertura |
| `TALUS_KINECT_VIDEO_FORMAT` | `rgb`, `bayer` | `rgb` | escolhe formato e encoding do vídeo |
| `TALUS_KINECT_DEPTH_FORMAT` | `mm`, `11bit`, `raw` | `mm` | escolhe profundidade métrica ou bruta |
| `TALUS_KINECT_FREENECT_LOG_LEVEL` | `fatal`, `error`, `warning`, `notice`, `info`, `debug`, `spew` | `fatal` | controla o log do libfreenect |

O driver também registra, a cada dois segundos, contadores de callbacks,
publicações, descartes e idade do último frame de RGB e profundidade. Essa
instrumentação permite separar falha de captura no libfreenect de atraso na
publicação ROS.

O restante deste README preserva a documentação original para ROS 2 Humble e
para os nós modulares.

This is a ROS2-based project designed to integrate and operate the Kinect v1 sensor using the libfreenect library. It provides a platform for accessing Kinect's audio, RGB, depth, tilt, and LED features within the ROS2 Humble environment, making it suitable for robotics and sensor-driven applications.

> **Note:**  
> This branch is designed for users who wish to operate Kinect v1 features as separate ROS2 nodes—such as RGB, depth, tilt, and LED—allowing you to launch and manage each capability independently. This modular approach is ideal for development, debugging, or when you only need specific sensor functions.  
>  
> If you require all features to run together in a unified node (for example, for full sensor integration or streamlined deployment), please switch to the `ros2-humble-unified` branch, which provides a combined solution for simultaneous operation of all Kinect v1 functionalities.



Here is my setup details:
- **Operating System**: Ubuntu 22.04
- **ROS2 Distribution**: Humble Hawksbill
- **Kinect Model**: Kinect v1 (kinect for windows: Model 1517)

Good news is I have also added the code to automatically upload the firmware when the Kinect is plugged in, so you don't have to manually run `freenect-micview` first.

For detailed libfreenect setup instructions, please refer to the [libfreenect README](./libfreenect.Readme.md).


Once libfreenect is set up, you can build this workspace and start using the Kinect v1 with ROS2.
I have created individual ROS2 packages for each of the Kinect's features, allowing you to use only what you need.


## Steps for Clean Building

### Start Fresh



```bash
# create your workspace
mkdir ~/Ros2-KinectV1

cd ~/Ros2-KinectV1
rm -rf build/ install/ log/
```

### Environment Setup

Make sure no ROS 1 is sourced:

```bash
unset AMENT_PREFIX_PATH
unset CMAKE_PREFIX_PATH
```

Source only ROS 2 Humble:

```bash
source /opt/ros/humble/setup.bash
```

### Build the Workspace



```bash
colcon build --symlink-install
```

### Source the Overlay

```bash
source install/setup.bash
```


# Running the Nodes

## Led Control:

### Terminal 1:
```bash
ros2 run ros2_kinect_led ros2_kinect_led_node

```
### Terminal 2:
```bash
# For solid red
ros2 topic pub --once /kinect/led_cmd std_msgs/String "data: 'red'"

# For blinking green
ros2 topic pub --once /kinect/led_cmd std_msgs/String "data: 'blink_green'"

# For solid green
ros2 topic pub --once /kinect/led_cmd std_msgs/String "data: 'green'"

# Turn off
ros2 topic pub --once /kinect/led_cmd std_msgs/String "data: 'off'"
``` 

Or use single command to test all these using the tests package by running the following command:

```bash
ros2 run ros2_tests led_test
```

## Tilt Control:
### Terminal 1:
```bash
ros2 run ros2_kinect_tilt ros2_kinect_tilt_node

```

### Terminal 2:
```bash
# Tilt to center
ros2 topic pub --once /kinect/tilt_cmd std_msgs/String "data: 'center'"

# Tilt down
ros2 topic pub --once /kinect/tilt_cmd std_msgs/String "data: 'down'"

# Tilt up
ros2 topic pub --once /kinect/tilt_cmd std_msgs/String "data: 'up'"

# Tilt to 15 degrees (positive angle is up)
ros2 topic pub --once /kinect/tilt_cmd std_msgs/String "data: 'set 15'"

# Tilt to -15 degrees (negative angle is down)
ros2 topic pub --once /kinect/tilt_cmd std_msgs/String "data: 'set -15'"
``` 

Or use single command to test all these using the tests package by running the following command:

```bash
ros2 run ros2_tests tilt_test
```

## Depth Image:

### Terminal 1:
```bash
ros2 run ros2_kinect_depth depth_node
```

### Terminal 2:
```bash
# View depth image
ros2 run ros2_tests depth_viewer
```


## RGB Image:
### Terminal 1:
```bash
ros2 run ros2_kinect_rgb rgb_node
```

### Terminal 2:
```bash
# View RGB image
ros2 run ros2_tests rgb_viewer
```

## Audio Stream:
### Terminal 1:
```bash
ros2 run ros2_kinect_mic_node ros2_kinect_mic_node        
``` 

### Terminal 2:
```bash
# Captures audio for 15 seconds and saves to mic_output.wav, while also trying to playing it back in real-time
ros2 run ros2_tests mic_listener
```

