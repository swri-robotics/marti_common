# swri_cli_tools

`swri_cli_tools` adds a `ros2 swri` command extension to `ros2cli` for introspecting running ROS 2 systems.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-cli-tools
```

## Usage

### `ros2 swri document`

Inspects running ROS 2 nodes and prints a bullet-list summary of each node's publishers, subscribers, service servers/clients, action servers/clients, and parameters to stdout:

```bash
ros2 swri document
```

Nodes without parameter services are listed without parameters, and reported on stderr. If a node stops responding, the types and values of its remaining parameters are shown as `Unknown`.

Options:

- `--hidden`: include hidden nodes (names starting with `_`).
- `-n NODE`, `--node NODE`: inspect only the specified node name(s) (repeatable).

Standard `ros2cli` daemon/node strategy flags (such as `--no-daemon`) are also supported.

## Python API

- `swri_cli_tools.document.document_system`: collects `NodeInfo` objects for running nodes and prints their interfaces and parameters.
- `swri_cli_tools.api`: `NodeInfo`, `ParameterInfo`, `print_node_info`, and `print_node_infos`.
- `swri_cli_tools.verb.VerbExtension`: `ros2cli` extension point (`swri_cli_tools.verb`) for adding verbs under `ros2 swri`.
