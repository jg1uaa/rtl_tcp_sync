TARGET = rtl_tcp_sync
CFLAGS = -pthread -Wall -g -O2 -I /usr/local/include -L /usr/local/lib -lrtlsdr

$(TARGET): $(TARGET).c
	$(CC) $(CFLAGS) $< -o $@

clean:
	rm -f $(TARGET)
