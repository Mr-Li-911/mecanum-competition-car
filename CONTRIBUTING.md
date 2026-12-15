# 队内协作

[报告实车问题](../../issues/new?template=field-test.yml) · [提交开发建议](../../issues/new?template=software.yml) · [查看进行中的 PR](../../pulls)

## 先说明问题

一次 Issue 只跟踪一个可验证的问题。对比位移时分别列出目标、里程计、地面实测值。注明车头方向、偏移正负和结束状态。串口输出中的蓝牙地址、用户名、电脑路径和照片定位信息要先去除。

## 从分支提交修改

有仓库写权限的队员从最新 main 创建分支。没有写权限的队员先 Fork，在个人仓库创建分支，然后向原仓库的 main 提交 PR。

```bash
git switch main
git pull --ff-only
git switch -c fix/lateral-braking
python -B tools/test_all.py
git status --short
```

仅暂存与本次调整有关的文件。用 `git diff --cached` 检查提交内容。提交后执行 `git push -u origin HEAD`，在 GitHub 打开 PR。说明关联 Issue、复现条件、预期改善及实测数据。一次只调整一类控制参数，方便比较和回退。

## 复核清单

1. 运行离线测试。C 代码改动时编译对应的嵌入式工程，参见 [README](README.md)。
2. 修改电机、急停、限位、通信超时或启动行为时，先检查失联与异常输入。实车测试由现场人员确认车体、净空、线缆、负载和断电条件。
3. 解析数据或软件仿真不能替代实车验证。明确写出未测试的工况。禁止把生产下载器、Flash 镜像、个人终端配置和未授权的第三方文档加入提交。
4. 提交原创贡献使用本项目的 GPL-3.0-only 许可。新增第三方代码要记录来源及原许可。
