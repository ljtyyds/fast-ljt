# Rofly Software Dev

## Toolchain

- Compilers: gcc/g++-9.4 as the default one in Ubuntu 20.04 
- Editor: vscode
- Code completion and highlithing tool: clangd (install the clangd extension in your vscode)

## Compilation
```bash
catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=on -DPYTHON_EXECUTABL=/usr/bin/python3
```
- `-DCMAKE_BUILD_TYPE=Release`: Tell CMake to build in Release mode
- `-DCMAKE_EXPORT_COMPILE_COMMANDS=on`: Tell CMake to generate `compile_commands.json` database for clangd to use 
- `-DPYTHON_EXECUTABL=/usr/bin/python3`: Tell CMake to use which python executable in case you are in a conda environment and the python executable may not be the system python, e.g., the conda python might be `/home/your_name/miniconda3/bin/python` and the system python is `/usr/bin/python3`