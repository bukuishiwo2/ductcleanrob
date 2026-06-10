#!/usr/bin/env bash

####################################################################################
# 说明：本脚本用于首次安装时，一键将service部署到/etc/systemd/system/下，并执行了       #
# systemctl daemon-reload                                                          #
# 注意：项目的根目录一定要在: /data/ductcleanrob下                                    #
####################################################################################

scripts_dir="/data/ductcleanrob/scripts"

echo "进入到${scripts_dir}目录下."
cd ${scripts_dir} && cp *.service /etc/systemd/system/ && systemctl daemon-reload || exit 1


for i in `ls *.service`;do
    systemctl start ${i}
    systemctl enable ${i}
done;
