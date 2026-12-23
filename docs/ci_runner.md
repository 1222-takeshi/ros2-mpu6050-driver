# GitHub-hosted CI

This public repository uses the standard GitHub-hosted `ubuntu-22.04-arm`
runner. Standard hosted runners are free for public repositories, including
ARM64; see the [GitHub runner reference](https://docs.github.com/en/actions/reference/runners/github-hosted-runners).
DGX Spark remains available for the separate inverted-pendulum repository.

Each job uses a fresh GitHub-hosted VM and a digest-pinned Jammy container with
ROS 2 Humble. Pushes to `main` and pull requests, including fork pull requests,
run all registered driver tests and lints. Fork workflow execution remains
subject to GitHub's repository approval policy. The job has read-only contents
permission and does not use `pull_request_target`.

The colcon workspace is created outside the checkout in a unique `RUNNER_TEMP`
directory. Test results are uploaded even on failure, then that job's temporary
workspace is removed. Check PR and post-merge `main` runs for the ARM64 runner,
all test/lint results, artifact upload, and workspace cleanup.

## Dependency cache

The CI job caches only dependency-resolution artifacts: the rosdep sources
cache (`~/.ros/rosdep`) and downloaded APT packages
(`/var/cache/apt/archives`). Colcon `build/` and `install/` trees are
intentionally not cached, so every run still performs a clean build and
validates the checked-out commit, CMake configuration, compiler, and package
definitions.

The cache key is
`<DEPENDENCY_CACHE_VERSION>-rosdep-apt-ubuntu-<VERSION_ID>-ros-<ROS_DISTRO>-<arch>-<hash>`,
where the Ubuntu version comes from the container's `/etc/os-release`, the
architecture from `uname -m`, and the hash is the SHA-256 of `package.xml`
concatenated with `.github/workflows/ci.yml` (container image digest and
`setup-ros` inputs). The workflow uses exact keys without `restore-keys`, so
changes to Ubuntu, ROS, ARM64 architecture, or dependency definitions never
reuse an old cache. Any edit to either file invalidates the hash
conservatively. Bump `DEPENDENCY_CACHE_VERSION` to discard a cache without such
an edit.

The cache is restored before `ros-tooling/setup-ros`, which downloads most of
the job's APT packages. It is saved only on a miss. While a key keeps hitting,
packages updated upstream are downloaded again on each run and the rosdep
database is not refreshed; bump `DEPENDENCY_CACHE_VERSION` to refresh both.

On a warm hit, `rosdep update` is skipped and APT reuses the downloaded
packages; `rosdep install --from-paths src --ignore-src -y`, the clean build,
and the test steps remain unchanged. On a cache miss, or if the cache
restore/save action fails (`continue-on-error`), the job falls back to the
original cold `rosdep update` and `rosdep install` path. APT package lists are
deliberately not cached to avoid stale repository indexes. The job disables the
container's `docker-clean` APT hook so downloaded `.deb` files survive until
the cache save step.

Each run writes stage timings (`setup-ros`, dependency install, build, test),
cache status (hit/miss and restore/save outcome), and the cache key to the
GitHub Actions job summary for cold-versus-warm comparison. The timings exclude
cache restore and save, so compare total job duration as well. When changing
this cache policy, compare at least two cold and two warm runs on the same ARM64
Ubuntu 22.04 + ROS 2 Humble image, and confirm that changing `package.xml`
produces a new key.

After successful migration checks, retire the driver-specific DGX runner
`mpu6050-driver-dgx-spark` and its user service. The inverted-pendulum runner is
independent and remains enabled.

Mock tests, production-backend file-descriptor tests, and ARM64 builds do not
measure Raspberry Pi I2C timing or qualify balancing. Hardware timing remains
tracked in #41; integration requirements and results remain in #61–#63.
