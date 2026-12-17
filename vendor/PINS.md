# Runtime source pin

The standard lifecycle, typed manipulation interfaces and Python SDK require the
matching Robonix runtime. The old `fb68bc52` runtime is not supported by this deployment.

- Repository: https://github.com/syswonder/robonix.git
- Commit: `9796350b65d4539378bdd0f4480f32096d335c36` (Robonix 1.1.0)

```bash
git clone https://github.com/syswonder/robonix.git vendor/robonix
git -C vendor/robonix checkout 9796350b65d4539378bdd0f4480f32096d335c36
git -C vendor/robonix submodule update --init --recursive
```

Rebuild the container after changing this pin; the runtime is baked into the image.
The same revision is used by the package submission CI.
