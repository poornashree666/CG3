# Smart Farming 3D Simulator (C++ + OpenGL + FreeGLUT)

Single-file **C++ + OpenGL (FreeGLUT)** 3D Smart Farming simulator built for **MinGW (`g++`) on Windows** — no JSON, Node, or multi-file build system required.

## Compile & Run (Windows MinGW + FreeGLUT)

```bat
g++ smart_farming.cpp -o smart_farming -lfreeglut -lopengl32 -lglu32
smart_farming.exe
```

## Features
- **105 Agricultural Crops** across 7 categories (`Grains`, `Vegetables`, `Fruits`, `Legumes`, `Cash Crops`, `Herbs & Spices`, `Forage`), with **Rice** in `#1` position.
- **6 Interactive Crop Plots** (`#1`–`#6`) with moisture-reactive soil, 6 botanical 3D archetypes (`Grain`, `Tall`, `Bush`, `Bloom`, `Root`, `Vine`), and 4 growth stages (`Seed`, `Seedling`, `Growing`, `Mature`).
- **7 Clickable 3D Structures** (`Farmhouse`, `Barn & Silo`, `Pond & Pump`, `Water Tower`, `Windmill`, spline-animated `Tractor`, rotating `Sprinklers` + water droplet particles).
- **Weather Modes** (`Sunny`, `Cloudy`, `Rainy`) with fog, clouds, rain, and wind-driven windmill speed.
- **OpenGL Control Deck** with crop search, category filter, inline plot picker, camera presets, activity log, Guide modal, and plain-text persistence in `data/farm-state.dat`.

## Controls
- **Left-drag (3D View)**: Orbit camera
- **Right-drag (3D View)**: Pan camera
- **Scroll Wheel**: Zoom 3D view / Scroll panel & crop list
- **Left-click (3D View)**: Select plot or farm structure
- **Arrow Keys**: Rotate camera
- **`Space`**: Pause / Resume crop growth
- **`I`**: Toggle Sprinklers
- **`T`**: Start / Pause Tractor
- **`W`**: Cycle Weather (`Sunny` / `Cloudy` / `Rainy`)
- **`R`**: Reset Camera
- **`1`–`6`**: Select Plot `#1`–`#6`
- **`Esc`**: Close Guide / Exit
