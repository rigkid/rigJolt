# rigJolt

![preview](examples/cloth/img/preview.png)

Jolt Physics leaf. `setup()` registers `JoltBackend` with **rigPhysics**. Hosts list this pack and never include a Jolt header.

Jolt is fetched into `third_party/Jolt` (v5.3.0) and built as its own static library.

```bash
cmake -S examples/cloth -B examples/cloth/build
cmake --build examples/cloth/build --target cloth
```

[API/docs](https://rigkid.github.io/rigJolt/)
