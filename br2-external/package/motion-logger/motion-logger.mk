MOTION_LOGGER_VERSION = 1.0
MOTION_LOGGER_SITE = $(BR2_EXTERNAL_MOTION_LOGGER_PATH)/../app
MOTION_LOGGER_SITE_METHOD = local

define MOTION_LOGGER_BUILD_CMDS
	$(TARGET_MAKE_ENV) $(MAKE) -C $(@D) \
	CC="$(TARGET_CC)" CFLAGS="$(TARGET_CFLAGS)" \
	LDFLAGS="$(TARGET_LDFLAGS)" BUILD=build/target
endef

define MOTION_LOGGER_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/build/target/motion-logger \
	$(TARGET_DIR)/usr/bin/motion-logger
endef

define MOTION_LOGGER_INSTALL_INIT_SYSV
	$(INSTALL) -D -m 0755 $(MOTION_LOGGER_PKGDIR)/S90motion-logger \
	$(TARGET_DIR)/etc/init.d/S90motion-logger
endef

$(eval $(generic-package))
