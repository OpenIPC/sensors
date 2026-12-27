ifeq ($(SENSOR_VERSION),infinity6c)
	EXTRA_CFLAGS += -D SIGMASTAR_MARUKO
endif
ifeq ($(SENSOR_VERSION),ifado)
	EXTRA_CFLAGS += -D SIGMASTAR_IFADO
endif

ifeq ($(SENSOR_VERSION),ifliegen)
	EXTRA_CFLAGS += -I$(KSRC)/drivers/sgs/include -I$(KSRC)/drivers/sgs_common/include -I$(KSRC)/drivers/sgs/include/ifliegen
endif

EXTRA_CFLAGS += -I $(PWD)/include -I $(KSRC)/drivers/sstar/include -D SENSOR_MODULE_VERSION=$(SENSOR_VERSION)
obj-m := $(patsubst $(PWD)/%.c,%.o,$(wildcard $(PWD)/sensor_config.c)) $(patsubst $(PWD)/%.c,%.o,$(filter-out %.mod.c,$(wildcard $(PWD)/*$(OPENIPC_SNS_MODEL)*.c)))

modules:
	$(MAKE) -C $(KSRC) M=$(PWD) modules
