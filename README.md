# rigJolt

![preview](examples/cloth/img/preview.png)

Jolt Physics leaf. `setup()` registers `JoltBackend` with **rigPhysics**. Hosts list this pack and never include a Jolt header.

Jolt is fetched into `third_party/Jolt` (v5.3.0) and built as its own static library.

```bash
cmake -S examples/cloth -B examples/cloth/build
cmake --build examples/cloth/build --target cloth
```

## Style

Format first-party `src/` and `examples/` with clang-format before commit (never `third_party/`).

```bash
./tools/format.sh
./tools/install-hooks.sh    # once per clone - pre-commit formats staged C/C++
```

Hooks only look for `clang-format` on PATH and warn, without formatting, when it is missing. Put it on PATH:

- **Windows:** install [LLVM](https://github.com/llvm/llvm-project/releases) (enable "Add LLVM to the system PATH"), or `winget install LLVM.LLVM`, then open a new shell. Confirm: `clang-format --version`.
- **macOS:** `brew install clang-format`
- **Linux:** `sudo apt install clang-format`

From a RigKit host checkout, `tools\install-hooks.bat` / `./tools/install-hooks.sh` wires every pack repo. Full policy: [RigKit packs Style](https://github.com/rigkid/RigKit/blob/main/packs/README.md#style).

[API/docs](https://rigkid.github.io/rigJolt/)
