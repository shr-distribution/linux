ifneq ($(wildcard $(KERNEL_SRC)/$(DEVICE_MODULES_REL_DIR)/Makefile.include),)
include $(KERNEL_SRC)/$(DEVICE_MODULES_REL_DIR)/Makefile.include
endif

modules modules_install clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(M) $(KBUILD_OPTIONS) KBUILD_EXTRA_SYMBOLS="$(EXTRA_SYMBOLS)" $(@)
ifneq (,$(wildcard ../fpsgo_int))
	$(MAKE) -C $(KERNEL_SRC) M=$(M)/../fpsgo_int $(KBUILD_OPTIONS) KBUILD_EXTRA_SYMBOLS="$(EXTRA_SYMBOLS)" $(@)
	cp -r $(O)/$(M)/../fpsgo_int/*.ko $(O)/$(M)/*.ko
endif
