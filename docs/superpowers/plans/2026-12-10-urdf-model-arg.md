# URDF Model Launch Argument Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让 `mid360_nav2_localization.launch.py` 和 `generate_nav2_maps.launch.py` 接受 `urdf_model` 参数（`pro` / `std` / 任意 `<stem>`），用型号名而非完整路径选择 URDF。

**Architecture:** 新增一个不依赖 ROS 的纯 Python 解析模块 `launch/urdf_model.py`，由两个 launch 文件通过 `sys.path` 加载。`_robot_urdf_path()` 的优先级依次为：显式 `robot_urdf` 路径 → `urdf_model` → 现有默认逻辑。`robot_urdf` 非空时行为完全不变。

**Tech Stack:** Python 3、ROS 2 Humble launch、`ament_index_python`。

**Spec:** 设计已在 2026-12-10 对话中批准；本文件的前两段即该短设计。

## Global Constraints

- 兼容：`robot_urdf` 非空时，两个 launch 的现有行为必须逐字保持不变。
- `urdf_model` 为空时，两个 launch 的现有默认选择必须保持不变（导航 launch：Pro 优先，否则 STD；generate_nav2_maps：只用 STD）。
- 不修改 `robot_version`，它与整车 URDF 是两件事。
- 解析模块只使用标准库，不引入新依赖。
- 解析失败必须抛错并列出可用型号，不能静默回退。

## Review Focus

- `urdf_model` 值包含空格或大写（` pro `、`PRO`）时仍能解析 → 由 Task 1 测试覆盖。
- 未知型号名：报错信息包含所有已安装 `.urdf` 的 stem → Task 1 测试覆盖。
- 未安装 `bw_pro_description` 却传 `urdf_model:=pro`：明确报错，而不是落到 STD → Task 1 测试覆盖（不传 pro 目录）。
- `std` 型号缺少 `std_v6_nav.urdf` 时回退到 `std_v6.urdf` → Task 1 测试覆盖。
- 显式 `robot_urdf` 优先于 `urdf_model`，即使 `urdf_model` 非法也不解析 → Task 2/3 的代码步骤保证（先返回路径）。

---

### Task 1: 解析模块与测试

**Files:**
- Create: `src/system/bw_fastlio_nav2/launch/urdf_model.py`
- Test: `src/system/bw_fastlio_nav2/test/test_urdf_model.py`

**Interfaces:**
- Produces: `resolve_urdf_model(model: str, urdf_dirs: Iterable[Path]) -> Path`，失败抛 `ValueError`。

- [ ] **Step 1: 写失败的测试**

`src/system/bw_fastlio_nav2/test/test_urdf_model.py`：

```python
"""Run directly: python3 test/test_urdf_model.py"""
import sys
import tempfile
from pathlib import Path


def main() -> None:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "launch"))
    from urdf_model import resolve_urdf_model

    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        pro = root / "pro"
        std = root / "std"
        pro.mkdir()
        std.mkdir()
        (pro / "pro_2_0_fast.urdf").write_text("<robot/>")
        (std / "std_v6_nav.urdf").write_text("<robot/>")
        (std / "std_v4.urdf").write_text("<robot/>")
        dirs = [pro, std]

        assert resolve_urdf_model("pro", dirs) == pro / "pro_2_0_fast.urdf"
        assert resolve_urdf_model("std", dirs) == std / "std_v6_nav.urdf"
        assert resolve_urdf_model("std_v4", dirs) == std / "std_v4.urdf"
        assert resolve_urdf_model(" PRO ", dirs) == pro / "pro_2_0_fast.urdf"

        # std falls back to std_v6.urdf when the nav variant is absent.
        (std / "std_v6_nav.urdf").unlink()
        (std / "std_v6.urdf").write_text("<robot/>")
        assert resolve_urdf_model("std", dirs) == std / "std_v6.urdf"

        # pro is unavailable when only the std package is installed.
        try:
            resolve_urdf_model("pro", [std])
        except ValueError as exc:
            assert "available" in str(exc) and "std_v4" in str(exc)
        else:
            raise AssertionError("pro must fail without bw_pro_description")

        # Unknown names must fail with the available list, not fall back.
        try:
            resolve_urdf_model("nope", dirs)
        except ValueError as exc:
            assert "std_v4" in str(exc)
        else:
            raise AssertionError("unknown model must fail")

    print("test_urdf_model: OK")


if __name__ == "__main__":
    main()
```

- [ ] **Step 2: 运行测试，确认失败**

Run: `python3 src/system/bw_fastlio_nav2/test/test_urdf_model.py`
Expected: FAIL with `ModuleNotFoundError: No module named 'urdf_model'`

- [ ] **Step 3: 实现解析模块**

`src/system/bw_fastlio_nav2/launch/urdf_model.py`：

```python
"""Resolve a short URDF model name against installed description packages."""
from __future__ import annotations

from pathlib import Path

_DEFAULT_NAMES = {
    "pro": ("pro_2_0_fast.urdf",),
    "std": ("std_v6_nav.urdf", "std_v6.urdf"),
}


def resolve_urdf_model(model: str, urdf_dirs) -> Path:
    key = str(model).strip().lower()
    if not key:
        raise ValueError("urdf_model must not be empty")
    dirs = [Path(directory) for directory in urdf_dirs]
    for name in _DEFAULT_NAMES.get(key, (f"{key}.urdf",)):
        for directory in dirs:
            candidate = directory / name
            if candidate.is_file():
                return candidate
    available = sorted({
        path.stem for directory in dirs if directory.is_dir()
        for path in directory.glob("*.urdf")})
    raise ValueError(
        f"unknown urdf_model {model!r}; available: "
        f"{', '.join(available) or '(none)'}")
```

- [ ] **Step 4: 运行测试，确认通过**

Run: `python3 src/system/bw_fastlio_nav2/test/test_urdf_model.py`
Expected: `test_urdf_model: OK`

### Task 2: 导航 launch 接入

**Files:**
- Modify: `src/system/bw_fastlio_nav2/launch/mid360_nav2_localization.launch.py`
  - import 区（约 1-38 行）
  - `_robot_urdf_path()`（270-285 行）
  - `DeclareLaunchArgument("robot_urdf", ...)`（1325 行）之后

**Interfaces:**
- Consumes: Task 1 的 `resolve_urdf_model(model, urdf_dirs)`。
- Produces: launch 参数 `urdf_model`（默认 `""`）。

- [ ] **Step 1: 加载解析模块并添加目录辅助函数**

在 `import` 区末尾（`from nav2_common.launch import RewrittenYaml` 之后）加：

```python
_LAUNCH_DIR = Path(__file__).resolve().parent
if str(_LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(_LAUNCH_DIR))

from urdf_model import resolve_urdf_model
```

在 `_robot_urdf_path()` 之前加：

```python
def _installed_urdf_dirs():
    """URDF directories of the installed description packages (Pro optional)."""
    directories = []
    for package in ("bw_pro_description", "bw_std_description"):
        try:
            directories.append(Path(get_package_share_directory(package)) / "urdf")
        except PackageNotFoundError:
            continue
    return directories
```

- [ ] **Step 2: 在 `_robot_urdf_path()` 中加入型号分支**

在 `argument` 判断之后、现有 `try: pro_share = ...` 之前插入：

```python
    model = LaunchConfiguration("urdf_model").perform(context).strip()
    if model:
        try:
            return resolve_urdf_model(model, _installed_urdf_dirs())
        except ValueError as exc:
            raise RuntimeError(str(exc)) from exc
```

- [ ] **Step 3: 声明 launch 参数**

在 `DeclareLaunchArgument("robot_urdf", default_value="")` 之后加：

```python
        DeclareLaunchArgument(
            "urdf_model",
            default_value="",
            description=(
                "Short URDF model name: pro, std, or any <name>.urdf stem in "
                "bw_pro_description/bw_std_description. Used only when "
                "robot_urdf is empty; empty keeps the current default."
            ),
        ),
```

- [ ] **Step 4: 语法检查**

Run: `python3 -m py_compile src/system/bw_fastlio_nav2/launch/mid360_nav2_localization.launch.py src/system/bw_fastlio_nav2/launch/urdf_model.py`
Expected: no output, exit 0.

### Task 3: generate_nav2_maps 接入

**Files:**
- Modify: `src/system/bw_fastlio_nav2/launch/generate_nav2_maps.launch.py`
  - import 区（约 40-50 行）
  - `_robot_urdf_path()`（134-141 行）
  - `DeclareLaunchArgument("robot_urdf", ...)`（约 233 行）之后

**Interfaces:**
- Consumes: Task 1 的 `resolve_urdf_model(model, urdf_dirs)`。
- Produces: launch 参数 `urdf_model`（默认 `""`），默认仍为 STD 模型。

- [ ] **Step 1: 加载解析模块并补 import**

把 `from ament_index_python.packages import ...` 改为：

```python
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
```

在 import 区末尾加：

```python
_LAUNCH_DIR = Path(__file__).resolve().parent
if str(_LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(_LAUNCH_DIR))

from urdf_model import resolve_urdf_model
```

- [ ] **Step 2: 添加目录辅助函数与型号分支**

在 `_robot_urdf_path()` 之前加与 Task 2 Step 1 相同的 `_installed_urdf_dirs()`。

在 `_robot_urdf_path()` 的 `argument` 判断之后、`urdf_dir = ...` 之前插入与 Task 2 Step 2 相同的分支。

- [ ] **Step 3: 声明 launch 参数**

在 `DeclareLaunchArgument("robot_urdf", ...)` 之后加与 Task 2 Step 3 相同的 `urdf_model` 声明。

- [ ] **Step 4: 语法检查**

Run: `python3 -m py_compile src/system/bw_fastlio_nav2/launch/generate_nav2_maps.launch.py src/system/bw_fastlio_nav2/launch/urdf_model.py`
Expected: no output, exit 0.

### Task 4: README 参数表

**Files:**
- Modify: `README.md`（"主要参数"表格，约 145-155 行）

- [ ] **Step 1: 在参数表末尾新增一行**

在 `mantis_protocol_version` 或表格最后一行之后加：

```markdown
| `urdf_model` | `""` | 按型号选择 URDF：`pro`、`std` 或 description 包中任意 `<名称>.urdf` 的 stem；仅当 `robot_urdf` 为空时生效，留空保持原有默认 |
```

- [ ] **Step 2: 检查渲染**

Run: `grep -n "urdf_model" README.md`
Expected: 命中新增行。

---

## Self-Review

- Spec coverage：`pro` / `std` / 任意 stem 映射（Task 1）；两个 launch 都接入（Task 2、3）；`robot_urdf` 优先与默认兼容（Global Constraints + Task 2/3 顺序）；README 说明（Task 4）。
- Step scan：每个步骤给出确切的代码或命令；无 TBD。
- Type consistency：`resolve_urdf_model(model, urdf_dirs) -> Path` 在 Task 1 定义，Task 2/3 一致使用。
- Review Focus 的五条均在 Task 1 测试或 Task 2/3 的步骤顺序中覆盖。
- 未主动 git commit：当前会话规则要求用户明确要求才提交。
