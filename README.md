<div align="center">

# Hi, I'm Tayhirro 👋

**Agent Harness · Sandbox · Agent Infra — 正在系统学习**

<a href="https://tayhirro.github.io/harness-notes/"><strong>学习站 / Harness Notes</strong></a> ·
<a href="https://tayhirro.github.io/"><strong>博客 / Blog</strong></a> ·
<a href="https://github.com/Tayhirro/Database/tree/main/agent"><strong>笔记库 / Vault</strong></a> ·
<a href="https://github.com/Tayhirro/ResearchLens"><strong>ResearchLens</strong></a>

</div>

---

## 🧭 关于我 · About

- 我现在集中在 **Agent Harness**、**Sandbox 沙箱** 和 **Agent Infra** 三块——正在系统学习，边读源码边记笔记，离"能独立做出来"还有距离。
  <br><i>I focus on <strong>Agent Harness</strong>, <strong>sandbox systems</strong> and <strong>Agent Infra</strong> — currently learning from source code and writing notes. Far from building one on my own.</i>
- 我用 **Obsidian** 记笔记，所有内容放在 [`Tayhirro/Database`](https://github.com/Tayhirro/Database)，博客站构建时直接从这个仓库拉取，所以笔记和文章是同一份真相来源。
  <br><i>I take notes in <strong>Obsidian</strong>. Everything lives in <code>Tayhirro/Database</code>, and my blog pulls posts from it at build time — notes and articles share one source of truth.</i>
- 我偏好**从底层原理搞懂**：一个概念要能讲清楚边界在哪、为什么这样设计，才算学会。
  <br><i>I like to understand things from the bottom up — a concept only counts as learned when I can explain where its boundaries are and why it was designed that way.</i>
- 欢迎交流，任何目的都行：聊天、探讨、合作。AI 时代信息容易越收越窄，主动走出信息茧房很有必要。
  <br><i>Happy to hear from anyone — a chat, a question, or a collaboration. In the AI era it's easy to get trapped in an information cocoon; stepping out of it matters.</i>

## 📚 笔记地图 · Notes Map

`Database/agent/` 下的知识库结构（79 篇 markdown）：

| 模块 | 篇数 | 状态 |
|------|:---:|------|
| [`llm/`](https://github.com/Tayhirro/Database/tree/main/agent/llm) | 53 | Transformer 结构、MoE、Norm、RoPE、训练范式、post-training |
| [`multi-agent/`](https://github.com/Tayhirro/Database/tree/main/agent/multi-agent) | 5 | 综述 110KB、总结 35KB、编排框架 18KB |
| [`tool/`](https://github.com/Tayhirro/Database/tree/main/agent/tool) | 2 | **harness 核心**：七层模型 + Function Calling / MCP / SWE-ReX / ACI 层级区分 |
| [`safety/`](https://github.com/Tayhirro/Database/tree/main/agent/safety) | 3 | 输出契约边界：执行授权、隐藏推理、上下文回写 |
| [`具身智能/`](https://github.com/Tayhirro/Database/tree/main/agent/具身智能) · [`自动驾驶/`](https://github.com/Tayhirro/Database/tree/main/agent/自动驾驶) | 4 | 总结与范式梳理 |
| `memory/` `planning/` `action/` `perception/` `evaluation/` | 9 | 只有索引，条目还没写 |

### Harness 相关笔记在哪

这块笔记**已经有了，只是没叫 harness 这个名字**：

- [`tool/README.md`](https://github.com/Tayhirro/Database/blob/main/agent/tool/README.md) — 七层模型里的「Agent 编排层」（主循环、状态、重试、trajectory）和「执行环境层」（sandbox、shell session、runtime）就是 harness 的主体
- [`multi-agent/orchestration/`](https://github.com/Tayhirro/Database/blob/main/agent/multi-agent/orchestration/MAS-Orchestration-Framework.md) — 编排层五单元：Planning / Policy / Execution & Control / State & Knowledge / Quality & Operations
- [`safety/OutputContractBoundary.md`](https://github.com/Tayhirro/Database/blob/main/agent/safety/OutputContractBoundary.md) — 模型输出如何变成执行授权，边界怎么划

还没写的是：sandbox 隔离的具体实现、runtime 的生命周期 / 调度 / 并发控制、容器与资源限制。
<br><i>What is missing: sandbox isolation internals, runtime lifecycle / scheduling / concurrency, container and resource limits.</i>

按 harness 视角整理好的阅读入口在 **[Harness Notes](https://tayhirro.github.io/harness-notes/)**，内容从这个仓库同步，待补清单见 [gaps](https://tayhirro.github.io/harness-notes/gaps)。
<br><i>A harness-oriented reading entry point lives at <a href="https://tayhirro.github.io/harness-notes/">Harness Notes</a>, synced from this vault.</i>

## 🔨 在做的东西 · Projects

| 项目 | 说明 |
|------|------|
| [**harness-notes**](https://github.com/Tayhirro/harness-notes) | Agent Harness / Sandbox / Agent Infra 学习站，内容从 `Database` 同步 |
| [**ResearchLens**](https://github.com/Tayhirro/ResearchLens) | 把论文和系统设计转成研究洞察：因果分析、证据检查、可迁移原则 |
| [**fl-native-bridge**](https://github.com/Tayhirro/fl-native-bridge) | FL Studio 引擎的原生 C 桥接，暴露为 MCP 工具 |
| [**BUPT_DNS_Server**](https://github.com/Tayhirro/BUPT_DNS_Server) | DNS 服务器实现 |

## 📊 基本数据 · By the Numbers

<!-- STATS:START -->
| 公开仓库<br><sub>Public repos</sub> | 关注者<br><sub>Followers</sub> | 笔记 Markdown<br><sub>Notes</sub> | Agent 专题笔记<br><sub>Agent notes</sub> |
| :---: | :---: | :---: | :---: |
| **28** | **11** | **850** | **79** |

<p align="center"><sub>最后更新 / Last updated · 2026-12-10 · 由 GitHub Actions 自动更新</sub></p>
<!-- STATS:END -->

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/Tayhirro/tayhirro/output/github-contribution-grid-snake-dark.svg">
    <source media="(prefers-color-scheme: light)" srcset="https://raw.githubusercontent.com/Tayhirro/tayhirro/output/github-contribution-grid-snake.svg">
    <img alt="github contribution grid snake animation" src="https://raw.githubusercontent.com/Tayhirro/tayhirro/output/github-contribution-grid-snake.svg">
  </picture>
</p>

---

<div align="center">
<sub>nothing is impossible</sub>
</div>
