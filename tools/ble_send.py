# -*- coding: utf-8 -*-
"""BLE 发送辅助：把长命令分片写入（ESP32 的 BLE 特征值缓冲只有 20 字节）"""
import asyncio

CHUNK = 18          # 留一点余量
CHUNK_GAP = 0.03    # 片间间隔


async def send_chunked(client, uuid_rx, cmd, wait=0.4):
    """分片发送一条命令（自动补 CRLF）"""
    data = (cmd + "\r\n").encode()
    for i in range(0, len(data), CHUNK):
        await client.write_gatt_char(uuid_rx, data[i:i + CHUNK], response=False)
        await asyncio.sleep(CHUNK_GAP)
    await asyncio.sleep(wait)


async def send_raw_chunked(client, uuid_rx, data, wait=0.4):
    for i in range(0, len(data), CHUNK):
        await client.write_gatt_char(uuid_rx, data[i:i + CHUNK], response=False)
        await asyncio.sleep(CHUNK_GAP)
    await asyncio.sleep(wait)
