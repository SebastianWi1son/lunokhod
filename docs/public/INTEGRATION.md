# 集成

消费方应按需引入具体组件，而不是把 lunokhod 根目录作为子项目：

```cmake
add_subdirectory(<lunokhod>/kinematics ${CMAKE_BINARY_DIR}/_ext/kinematics)
target_link_libraries(fw PRIVATE kinematics)
```

组件被其他工程引入时进入库模式，不生成本仓库的测试、示例和工具。使用前请阅读目标组件 README，并用消费方自己的工具链验证配置。

如果同时使用多个组件，先引入 `contracts`，再引入所需组件；CMake 会复用已经存在的 target，避免重复定义：

```cmake
add_subdirectory(<lunokhod>/contracts ${CMAKE_BINARY_DIR}/_ext/contracts)
add_subdirectory(<lunokhod>/kinematics ${CMAKE_BINARY_DIR}/_ext/kinematics)
add_subdirectory(<lunokhod>/odometry ${CMAKE_BINARY_DIR}/_ext/odometry)
target_link_libraries(fw PRIVATE contracts kinematics odometry)
```

组件使用 C++17。`wheel` 还公开依赖仓内 vendored 的 `ctlkit` 头文件和实现；通过其 CMake target 接入即可，不需要另行配置该依赖。
