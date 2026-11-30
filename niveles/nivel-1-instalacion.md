# Nivel 1 — Instalación de Isaac Sim (full Version 6.2.0) + Isaac Lab

Esta guía instala, desde cero, Isaac Sim en su modalidad "full" junto con Isaac Lab, usando un entorno virtual gestionado con `uv`. Al terminar tendrás un único entorno en el que conviven Isaac Sim 6.2.0 e Isaac Lab 3.0.0, y sabrás cómo abrir todo desde PowerShell.

## Requisitos previos

- Windows 10/11 de 64 bits.
- GPU NVIDIA RTX (serie 20 en adelante recomendada) con drivers actualizados.
- Al menos 50 GB libres en disco y 32 GB de RAM recomendados.
- Conexión a internet (la instalación descarga varios GB de paquetes).

## 1. Instalar `uv`

`uv` es el gestor de entornos y paquetes de Python que se usará para todo el proceso. Desde PowerShell:

```powershell
powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
```

Verifica la instalación cerrando y reabriendo PowerShell, y ejecutando:

```powershell
uv --version
```

## 2. Elegir la carpeta base del proyecto

Todo el entorno se instalará dentro de una carpeta de trabajo propia, por ejemplo `D:\nvidia`. Crea la carpeta y entra en ella:

```powershell
New-Item -ItemType Directory -Force D:\nvidia
cd D:\nvidia
```

Para que `uv` guarde el intérprete de Python y su caché dentro de esa misma unidad (en vez de en `AppData`), define estas variables de entorno antes de continuar:

```powershell
$env:UV_PYTHON_INSTALL_DIR = "D:\nvidia\uv_python"
$env:UV_CACHE_DIR = "D:\nvidia\uv_cache"
```

## 3. Crear el entorno virtual

```powershell
uv venv env_isaaclab --python 3.12
```

Esto crea el entorno en `D:\nvidia\env_isaaclab`, con Python 3.12.

## 4. Instalar Isaac Sim (versión full) vía pip

Con el entorno creado, instala el paquete completo de Isaac Sim (incluye todas las extensiones y la caché de extensiones):

```powershell
uv pip install --python D:\nvidia\env_isaaclab "isaacsim[all,extscache]==6.2.0.0" --extra-index-url https://pypi.nvidia.com
```

Esto deja, entre otros, el ejecutable `isaacsim.exe` dentro de `D:\nvidia\env_isaaclab\Scripts\`.

## 5. Clonar Isaac Lab

Clona el repositorio oficial de Isaac Lab, en la versión 3.0.0, dentro de la misma carpeta base:

```powershell
cd D:\nvidia
git clone https://github.com/isaac-sim/IsaacLab.git
cd IsaacLab
git checkout v3.0.0
```

## 6. Instalar Isaac Lab dentro del entorno

Desde la carpeta `IsaacLab`, instala el proyecto (y sus dependencias: PyTorch con soporte CUDA, rsl-rl, etc.) en el mismo entorno `env_isaaclab`:

```powershell
uv pip install --python D:\nvidia\env_isaaclab -e .
```

Esto resuelve las dependencias declaradas en `pyproject.toml`, incluyendo PyTorch (build con CUDA) y `rsl-rl`.

## 7. Verificar la instalación

Comprueba que el entorno reconoce ambos paquetes:

```powershell
D:\nvidia\env_isaaclab\Scripts\python.exe -c "import isaacsim; import isaaclab; print('OK')"
```

Si imprime `OK` sin errores, la instalación quedó completa.

## 8. Abrir Isaac Sim desde PowerShell

```powershell
& "D:\nvidia\env_isaaclab\Scripts\isaacsim.exe"
```

Si `uv` no encuentra el Python del entorno (por ejemplo, en una terminal nueva), define antes las mismas variables del paso 2:

```powershell
$env:UV_PYTHON_INSTALL_DIR = "D:\nvidia\uv_python"
$env:UV_CACHE_DIR = "D:\nvidia\uv_cache"
& "D:\nvidia\env_isaaclab\Scripts\isaacsim.exe"
```

## 9. Abrir Isaac Lab desde PowerShell

```powershell
& "D:\nvidia\env_isaaclab\Scripts\isaaclab.exe"
```

## 10. Ejecutar un script Python cualquiera del entorno

```powershell
D:\nvidia\env_isaaclab\Scripts\python.exe ruta\al\script.py
```

> **Nota:** no es necesario (ni recomendable) activar el entorno con `activate.ps1`, ya que la política de ejecución de PowerShell suele bloquearlo. Basta con llamar directamente a los ejecutables dentro de `env_isaaclab\Scripts\` usando `& "ruta\al\exe"`.

---

Con esto queda lista la instalación full de Isaac Sim + Isaac Lab. El siguiente nivel cubrirá la creación de escenas y el control de robots dentro de este entorno.
