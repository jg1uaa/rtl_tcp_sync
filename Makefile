TARGET = rtl_tcp_sync
CFLAGS = -pthread -Wall -O2 $(shell pkg-config --cflags --libs librtlsdr)

$(TARGET): $(TARGET).c
	$(CC) $< $(CFLAGS) -o $@

clean:
	rm -f $(TARGET)
