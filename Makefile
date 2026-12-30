PYTHON ?= python3

.PHONY: help menu autostart-enable autostart-disable autostart-status nav-check nav-nodes nav-logs

help:
	@echo 'make menu              打开导航管理菜单'
	@echo 'make autostart-enable  添加自启'
	@echo 'make autostart-disable 移除自启'
	@echo 'make autostart-status  服务状态'
	@echo 'make nav-check         检查安装'
	@echo 'make nav-nodes         双域节点'
	@echo 'make nav-logs          服务日志'

menu autostart-enable autostart-disable autostart-status nav-check nav-nodes nav-logs:
	@$(PYTHON) installer/nav_services.py $@
