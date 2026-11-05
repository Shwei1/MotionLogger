OF := output

all:
	make -C $(OF)

config:
	make -C $(OF) menuconfig

