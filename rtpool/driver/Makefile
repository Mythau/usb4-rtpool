obj-m := thunderbolt_rtpool.o
ccflags-y += -I$(src)/../include

ifeq ($(RTPOOL_GPU_TRIALS),1)
ccflags-y += -DRTPOOL_GPU_TRIALS
endif
