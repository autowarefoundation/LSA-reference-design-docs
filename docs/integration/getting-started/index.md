# Getting started

Foundational setup for deploying Autoware on Ubuntu 22.04 (AMD64/ARM64).

## Deployment overview

```mermaid
graph TD
    A[Configure Host System] --> B[Pull Docker Image]
    B --> C[Enter Container]
    C --> D[Configure Environment]
    D --> E[Install Autoware Packages]
    E --> F[Verify Installation]
    
    style A fill:#e3f2fd
    style F fill:#c8e6c9
```

## System requirements

### Hardware requirements

#### Minimum specifications
- **CPU**: 8-core x86_64 (Intel/AMD) or ARMv8 (ARM64)
- **RAM**: 32 GB (16 GB for simulation-only)
- **Storage**: 30 GB of free space
- **GPU**: NVIDIA GPU with CUDA 11.8+ and Compute Capability 5.0+ (required for perception)

#### Recommended specifications
- **CPU**: 16+ cores
- **RAM**: 64 GB+
- **Storage**: 100 GB+ SSD
- **GPU**: NVIDIA RTX 3080+ (x86_64) or AGX Orin (ARM)

### Network
- Gigabit Ethernet for sensors
- Internet access for setup
- Optional: Secondary interface for vehicle communication

### Operating system
- Ubuntu 22.04 LTS
- Kernel 5.15+
- Real-time kernel recommended for production

## Deployment options

Choose between two deployment approaches:

1. **Native Installation** - Direct installation on the host system
2. **Containerized Deployment** (Recommended) - Using Docker for isolation and reproducibility

## System preparation

### 1. Install essential packages

```bash
# Update package lists and upgrade system
sudo apt update && sudo apt upgrade -y

# Install essential tools
sudo apt install -y \
  build-essential \
  cmake \
  git \
  wget \
  curl \
  gnupg \
  lsb-release \
  software-properties-common \
  python3-pip \
  python3-venv \
  ansible
```


## Containerized deployment workflow

If you prefer to install Autoware on Intel/AMD-based ECUs from native source code, you may refer to [this page](../x86-64-ecu/source-installation.md) and skip the remaining of this page.


This section describes the recommended containerized deployment approach using Docker, Ansible, and Debian packages.

### 1. Configure host system

Before deploying containers, ensure your host system has the necessary tools:

1. **Install Docker Engine**: Follow the [official Docker installation guide for Ubuntu](https://docs.docker.com/engine/install/ubuntu/)
   ```bash
   # After installation, add user to docker group
   sudo usermod -aG docker $USER
   newgrp docker
   ```

2. **Install NVIDIA Container Toolkit**: Follow the [official NVIDIA installation guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
   - **Note**: Pre-installed with JetPack on NVIDIA Jetson devices

3. **Install NVIDIA Driver**: Ensure NVIDIA drivers are installed on the host
   ```bash
   # Verify NVIDIA driver installation
   nvidia-smi
   ```

### 2. Pull pre-configured images

Use the Docker images of the Autoware 2.0.0 release. They include CUDA, cuDNN, and TensorRT. The images are multi-arch, so the same tag works on x86-64 ECUs and on NVIDIA Jetson (arm64). The campus shuttle uses ROS 2 Humble, because JetPack 6 is based on Ubuntu 22.04.

```bash
# Runtime image
docker pull ghcr.io/autowarefoundation/autoware:universe-cuda-humble-2.0.0

# Development image, to build your vehicle and sensor packages
docker pull ghcr.io/autowarefoundation/autoware:universe-devel-cuda-humble-2.0.0
```

For the list of the images, see [Docker installation](https://autowarefoundation.github.io/autoware-documentation/main/installation/autoware/docker-installation/) in the Autoware documentation.

**Note**: These images include CUDA pre-installed. For custom CUDA installations, see [Workflow Customization](../workflow-customization/index.md).

### 3. Enter container environment

Launch the container with GPU support and necessary mounts:

```bash
docker run -it --name autoware-dev \
  --gpus all \
  --runtime nvidia \
  --network host \
  --privileged \
  -v ~/autoware-deployment:/workspace \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -e DISPLAY=$DISPLAY \
  <image-name> \
  /bin/bash
```

Replace `<image-name>` with the image you pulled in step 2.

### 4. Use Autoware in the container

The runtime image already contains Autoware 2.0.0 in `/opt/autoware`. Its entrypoint sources `/opt/ros/humble/setup.bash` and `/opt/autoware/setup.bash`, so you do not need to install Autoware again. For the full `docker run` command, with the map and the model volumes, see [Usage](https://github.com/autowarefoundation/autoware/blob/2.0.0/docker/README.md#usage) in the Autoware repository.

To build your own packages, for example the vehicle interface and the sensor kit of the shuttle, use the development image and build them in a workspace on top of `/opt/autoware`.

### 5. Verification

Verify the installation is successful:

```bash
# Check ROS 2 installation
ros2 --version

# Check Autoware packages
ros2 pkg list | grep autoware

# Verify CUDA (should show GPU information)
nvidia-smi

# Run a simple test
ros2 launch autoware_launch planning_simulator.launch.xml
```

If all checks pass, your containerized Autoware environment is ready for use.


## Post-installation verification

This section uses a shell script to verify if the Autoware is successfully deployed to the system.

### 1. System check script

Download the system check script [here](assets/verify-installation.sh) and move the shell script to the working directory. Executes the verification script to verify the deployment.

```bash
chmod +x verify-installation.sh
./verify-installation.sh
```

### 2. Test basic functionality

Follow the [tutorial](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/ad-hoc-simulation/planning-simulation/) to run the planning simulation.

## Next steps

With the base system configured, proceed to one of the following sections:

1. **[x86_64-based ECU Configuration](../x86-64-ecu/index.md)** for Intel/AMD platforms
2. **[ARM-based ECU Configuration](../arm-ecu/index.md)** for NVIDIA Jetson and the other ARM platforms
