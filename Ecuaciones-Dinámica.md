```bash
wget -qO- https://drake-apt.csail.mit.edu/drake.asc | gpg --dearmor - | sudo tee /etc/apt/trusted.gpg.d/drake.gpg >/dev/null
```

```bash
echo "deb [arch=amd64] https://drake-apt.csail.mit.edu/$(lsb_release -cs) $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/drake.list >/dev/null
```

```bash
sudo apt update
sudo apt upgrade
sudo apt install --no-install-recommends drake-dev
```

En bashrc
```bash
# ——— Drake environment ———
# 1) Figure out which python3 minor version (e.g. "3.10")
DRK_PY_VER=$(python3 - <<<'import sys;print(f"{sys.version_info.major}.{sys.version_info.minor}")')

# 2) Add Drake’s executables (optional if you only use the Python API)
export PATH="/opt/drake/bin:${PATH}"

# 3) Point Python at Drake’s site‑packages so `import pydrake` works
export PYTHONPATH="/opt/drake/lib/python${DRK_PY_VER}/site-packages:${PYTHONPATH}"
```

Probar en bash
```bash
python3 - <<EOF
import pydrake
print("✅ pydrake loaded from", pydrake.__file__)
EOF
```




Dentro del Paquete
```cmake
find_package(Drake REQUIRED)



add_executable(drake_dynamics_node src/drake_dynamics_node.cpp)
ament_target_dependencies(drake_dynamics_node
  rclcpp
)
target_link_libraries(drake_dynamics_node
  Drake::multibody_plant
  Drake::multibody_parsers
  Drake::common
  # …any other Drake libs you need…
)
install(TARGETS drake_dynamics_node
  DESTINATION lib/${PROJECT_NAME}
)

```