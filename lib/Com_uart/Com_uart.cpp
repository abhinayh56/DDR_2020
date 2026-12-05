#include "Com_uart.h"

Com_uart::Com_uart()
{
	crc8_param.polynomial    = 0x07;
	crc8_param.initial_value = 0x00;
	crc8_param.refIn         = false;
	crc8_param.refOut        = false;
	crc8_param.xoROut        = 0x00;
}

void Com_uart::init(HardwareSerial &serial, unsigned long baud, float timeout_rx_s, float main_loop_freq, float com_uart_tx_freq, uint8_t ddr_id)
{
	_serial = &serial;
	_serial->begin(baud);
	tx_pkt.drive_mode = 0x00;
	tx_pkt.id = ddr_id;
	com_uart_tx_counter_max = (unsigned long)(main_loop_freq / com_uart_tx_freq);
	last_t_rx_us = micros();
	timeout_rx_us = (unsigned long)(timeout_rx_s * 1000000.0);
}

void Com_uart::com_rx(uint8_t &drive_mode, float &cmd_1, float &cmd_2)
{
	// start_byte, drive_mode, data_1, data_2, end_byte
	while (_serial->available())
	{
		uint8_t data = _serial->read();
		if (data == 0x21)
		{
			rx_buff_index = 0;
		}
		rx_buff[rx_buff_index] = data;
		rx_buff_index++;

		if (rx_buff_index > 12)
		{
			rx_buff_index = 12;
		}

		if (data == 0x23)
		{
			if(
				(rx_buff[0] == 0x21) &&
				(rx_buff[12] == 0x23) &&
				(rx_buff[11] == calc_crc8((const uint8_t*)&rx_buff + 1, 10, crc8_param.polynomial, crc8_param.initial_value, crc8_param.refIn, crc8_param.refOut, crc8_param.xoROut)) &&
				(rx_buff[1] == tx_pkt.id)
			)
			{
				memcpy(&rx_pkt, rx_buff, 13);
				last_t_rx_us = micros();
			}
		}
	}

	if ((micros() - last_t_rx_us) > timeout_rx_us)
	{
		drive_mode = 0;
		cmd_1 = 0;
		cmd_2 = 0;
	}
	else
	{
		drive_mode = rx_pkt.drive_mode;
		cmd_1 = rx_pkt.cmd_1;
		cmd_2 = rx_pkt.cmd_2;
	}
}

void Com_uart::com_tx(const uint8_t drive_mode, const float x, const float y, const float th, const float v, const float w, const float w_L, const float w_R)
{
	if (com_uart_tx_counter == com_uart_tx_counter_max)
	{
		tx_pkt.t_millis = millis();
		tx_pkt.drive_mode = drive_mode;
		tx_pkt.x = (float)x;
		tx_pkt.y = (float)y;
		tx_pkt.th = (float)th;
		tx_pkt.v = (float)v;
		tx_pkt.w = (float)w;
		tx_pkt.w_R = (float)w_R;
		tx_pkt.w_L = (float)w_L;
		tx_pkt.crc = calc_crc8((const uint8_t*)&tx_pkt + 1, 34, crc8_param.polynomial, crc8_param.initial_value, crc8_param.refIn, crc8_param.refOut, crc8_param.xoROut);
		memcpy(tx_buff, &tx_pkt, 37);
		_serial->write(tx_buff, 37);
	}

	com_uart_tx_counter++;

	if (com_uart_tx_counter > com_uart_tx_counter_max)
	{
		com_uart_tx_counter = 1;
	}
}

uint8_t Com_uart::calc_crc8(const uint8_t *data, size_t length, uint8_t polynomial, uint8_t initial, bool ref_in, bool ref_out, uint8_t xor_out)
{
	uint8_t crc = initial;

	for (size_t i = 0; i < length; ++i)
	{
		uint8_t byte = data[i];

		// Reflect input byte if required
		if (ref_in)
		{
			uint8_t reversed = 0;

			for (int j = 0; j < 8; ++j)
			{
				reversed = (reversed << 1) | (byte & 0x01);
				byte >>= 1;
			}

			byte = reversed;
		}

		crc ^= byte;

		// CRC calculation
		for (int j = 0; j < 8; ++j)
		{
			if (crc & 0x80)
				crc = (crc << 1) ^ polynomial;
			else
				crc <<= 1;
		}
	}

	// Reflect output if required
	if (ref_out)
	{
		uint8_t reversed = 0;

		for (int j = 0; j < 8; ++j)
		{
			reversed = (reversed << 1) | (crc & 0x01);
			crc >>= 1;
		}

		crc = reversed;
	}

	return crc ^ xor_out;
}