# 联网与隐私 / Network use and privacy

Ohmseek 仿真时不联网。程序里只有两处会联网，都可以不用。

## 1. 每天查一次新版本（可以关）

- 只有 Windows 发行包会查，自己编译的不查。每天最多一次，在后台进行，查不到就算了，不影响仿真。
- 只读 Gitee 上公开的最新发行版信息，连不上再读 GitHub。不发送电路、代码、邮箱，也不发送您用的版本号，不经过我们的服务器。和打开网页一样，这两个网站能看到您的 IP 地址。
- 只提示，不自动更新。运行 `.\ohmseek update` 才下载和替换文件。
- 关掉：`.\ohmseek update --off`，再打开用 `--on`。环境变量 `OHMSEEK_NO_UPDATE_CHECK=1` 也能关。

## 2. 反馈问题（您按了回车才发）

- 出错时，程序在本机存一份记录：命令、错误信息、出错时用到的文件在哪。目录和用户名会先从命令和错误信息里去掉。这份记录不会自动发出去。
- 运行 `.\ohmseek report`，程序先列出要发的内容：Ohmseek 版本、系统版本、界面语言、命令、错误信息，以及您写的说明。按回车才发。
- 网表和 C 代码默认不附，您选了才附，附的时候是原文。
- 联系方式可以不留。留了会记在本机，下次反馈自动带上；`.\ohmseek report --forget-contact` 删掉。
- 内容发到宁波锐克尔电子有限公司的服务器，只用来修问题和回复您，不公开，不转给别人。IP 地址只在内存里用来限制次数，不保存。
- 想删掉已经发出的内容：再发一次反馈，`--say` 里写上原来的编号。
- 不想联网：`.\ohmseek report --text` 只生成一段文字，由您自己决定发给谁。

本机记录放在 `%LOCALAPPDATA%\Ohmseek`（Linux 是 `~/.local/state/ohmseek`），可以整个删掉。

---

Simulations never use the network. Only two features do, and both are optional.

**Daily check for a new version (can be turned off).** Only the Windows package does this, at most once a day and in the background. It reads the public release information on Gitee, or on GitHub if Gitee cannot be reached. It sends no circuit, code, email address or version number, and does not contact our servers. As with any web request, those two sites can see your IP address. Nothing is installed until you run `.\ohmseek update`. To turn the check off, run `.\ohmseek update --off` or set `OHMSEEK_NO_UPDATE_CHECK=1`.

**Reporting a problem (sent only after you press Enter).** When a run fails, Ohmseek saves a record on your computer: the command, the error message and where the input files are. Folders and user names are removed from the command and the message. Nothing is sent automatically. `.\ohmseek report` first shows what would be sent: the Ohmseek and system versions, the message language, the command, the error message and any remark you add. The netlist and C code are attached, unmodified, only if you choose so. A contact is optional; it is remembered on your computer until you run `.\ohmseek report --forget-contact`. Reports go to a server run by the copyright holder, Ningbo Raykor Electronics Co., Ltd., and are used only to fix problems and to answer you. They are not published or passed on. IP addresses are used in memory to limit the number of reports and are not stored. To have a report deleted, send another one that gives its number. `.\ohmseek report --text` prints a text for you to send yourself, without using the network.

Local records are in `%LOCALAPPDATA%\Ohmseek` (`~/.local/state/ohmseek` on Linux) and can be deleted at any time.
