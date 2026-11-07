OF := output

buildroot:
	make -C $(OF)

config:
	make -C $(OF) menuconfig



