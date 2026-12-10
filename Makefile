OF := output

APPDIR := app

buildroot:
	make -C $(OF)

config:
	make -C $(OF) menuconfig

saveconfig:
	make -C $(OF) saveconfig

app:
	make -C $(APPDIR)

.PHONY: config buildroot app


