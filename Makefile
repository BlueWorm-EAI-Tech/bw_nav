PYTHON ?= python3

.PHONY: help menu autostart-enable autostart-disable autostart-status nav-check nav-nodes nav-logs

help:
	@echo 'make menu              打开导航管理菜单'
	@echo 'make autostart-enable  添加导航管理服务开机自启（不立即启动）'
	@echo 'make autostart-disable 移除导航管理服务开机自启（不停止运行）'
	@echo 'make autostart-status  查看运行和自启状态'
	@echo 'make nav-check         检查导航安装和用户服务'
	@echo 'make nav-nodes         查看控制域和导航域节点'
	@echo 'make nav-logs          查看本次开机的服务日志'

menu autostart-enable autostart-disable autostart-status nav-check nav-nodes nav-logs:
	@$(PYTHON) installer/nav_services.py $@
