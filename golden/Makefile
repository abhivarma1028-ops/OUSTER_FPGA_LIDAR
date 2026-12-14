CFLAGS ?= -O2 -Wall -Wextra -std=c99 -fPIC
all: liblidar_model.so liblidar_dpi.so
liblidar_model.so: lidar_model.c lidar_model.h
	$(CC) $(CFLAGS) -shared -o $@ lidar_model.c
liblidar_dpi.so: lidar_dpi.c lidar_model.c lidar_model.h
	$(CC) $(CFLAGS) -shared -o $@ lidar_dpi.c lidar_model.c
clean:
	rm -f *.so
