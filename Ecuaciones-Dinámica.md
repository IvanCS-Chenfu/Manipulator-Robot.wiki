```bash
sudo apt install python3.10-venv
```

```bash
# In your workspace (or anywhere you like):
python3 -m venv ~/pin-env
source ~/pin-env/bin/activate
```

```bash
pip install --upgrade pip
pip install numpy
```

```bash
pip install pin
```

```bash
# If you’re in your virtualenv:
pip install eigenpy

# Or system‑wide on Ubuntu:
sudo apt update
sudo apt install python3-eigenpy libeigenpy-dev
```

```bash

```

```bash

```


```bash
# Ubuntu prerequisites
sudo apt update
sudo apt install -y git cmake build-essential libeigen3-dev
pip install catkin_pkg


# Clone & build
cd
git clone https://github.com/stack-of-tasks/pinocchio.git
cd pinocchio
```

```bash
python3 - <<EOF
import pinocchio, eigenpy, numpy
print("OK:", pinocchio.__version__, eigenpy.__version__)
EOF
```


```bash
pip install pyyaml
```

```bash
python3 - <<EOF
import yaml
print("YAML OK, version", yaml.__version__)
EOF
```

```bash

```

```bash
sudo apt update
sudo apt install ros-iron-gazebo-ros-pkgs
```

```bash

```