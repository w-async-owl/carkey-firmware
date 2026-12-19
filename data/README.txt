占位文件：让 PlatformIO 的 "Upload Filesystem Image" 任务有东西可打包。

固件本身不使用文件系统（配置全在 NVS 里）。这个 data 目录和分区表末尾那块
spiffs 只是为了不让那个任务在误点时直接报错退出。

以后要放静态资源（语音、图标）再来这里加。