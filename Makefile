PYTHON ?= python3

NAV_COMMANDS := menu autostart-enable autostart-disable autostart-status nav-check nav-nodes nav-logs \
                host-start host-stop host-restart nav-migrate nav-start nav-stop nav-restart nav-health
.PHONY: help $(NAV_COMMANDS)

help:
	@echo 'make menu              打开导航管理菜单'
	@echo 'make autostart-enable  添加自启'
	@echo 'make autostart-disable 移除自启'
	@echo 'make autostart-status  服务状态'
	@echo 'make nav-check         检查安装'
	@echo 'make nav-nodes         双域节点'
	@echo 'make nav-logs          服务日志'
	@echo 'make host-start / host-stop / host-restart  启动、停止、重启巡检宿主'
	@echo 'make nav-migrate       备份并迁移已知旧版导航服务'
	@echo 'make nav-start / nav-stop / nav-restart     启动、停止、重启当前地图导航'
	@echo 'make nav-health        导航健康检查'

$(NAV_COMMANDS):
	@$(PYTHON) installer/nav_services.py $@
