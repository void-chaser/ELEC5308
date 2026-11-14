# Group 2 自主驾驶项目

[group2/](group2/)来自课程组织的 Assignment 2 仓库 `main`，提交 `55ecb51`。它比个人 fork 的 `76d95dc` 多 1 个提交。项目在 Assignment 1 的可复用感知、规划和控制库上延伸，最终在 Webots 城市路网里完成导航、交通灯处理、变道及停车。运行入口见[项目 README](group2/README.md)，技术结果和局限见[Assignment 2 技术报告](group2/docs/5308_A2_technical_report.pdf)。

演示从 [Webots 城市世界](group2/examples/webots_demo/worlds/group2_city_demo.wbt)启动，可在 Robot Window 选择 D1–D11。报告记录了 5 m/s 基线的 22/22 次成功泊车，以及早期动态回归的 21/22 次首次成功，剩余一次重试成功。这些结果对应报告标注的不同实验版本。通过 Windows 克隆归档时，建议使用短路径并启用 Git 的 `core.longpaths`，以便完整检出实验记录。

[materials/](materials/)收录 Assignment 1 官方要求和当时的演示准备手册。手册对应早期版本 `8977056`，适合回看项目从需求、接口和测试走到演示的过程。最终项目中也保留了[Assignment 1 小组技术报告](group2/docs/Assignment1_Technical_Report.pdf)。

2026-11-14 核对时，工作区中的 Assignment 1 本地 `main` 为 `8cac20e`，个人 fork 为 `64bc2ad`，课程组 `main` 为 `3470303`，分别相差 10 和 2 个提交。旧仓库的本地 CARLA 实验有尚未提交的工作，归档的项目版本以课程组的 Assignment 2 Webots 提交为准。
