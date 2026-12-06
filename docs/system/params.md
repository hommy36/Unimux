# params

参数仓库:运行时可改、断电保留。

## 形状

`ParamStore` 不持有值,只持有指向装配层真实变量的指针、名字与范围。上位机改参数直接改到真实变量,不需要「改完再 apply」,也不为每个参数分配存储。

登记:`params.add(system::Param<float>{"kp", &kp, 0.0F, 5.0F})`,返回参数下标。

写入:`params.set_float(index, 3.5F)`,`kp` 立刻变成 3.5。

- 类型目前只支持 `float`,覆盖 PID、限幅、零偏、采样率;`T` 不是 `float` 时 `add()` 返回 `Unsupported`。
- 写入按 `min` / `max` 钳位;不需要钳位时把范围设成浮点数的极值。NaN 被拒绝。
- 名字必须唯一,重复返回 `Busy`;表满返回 `Overflow`。

## 持久化

`save()` / `load()` 走 `pal::FlashPort`,偏移相对 region 起点。

- 镜像布局:头部 16 字节(魔数、版本、条目数、CRC-32)加每条 8 字节(名字的 FNV-1a 哈希加值),小端。
- 名字不落进 Flash,只留哈希;`load()` 先整幅校验再改值,任何一条不通过都不动装配层的变量。
- `offset` 必须是擦除单元的起点;镜像长度按 `write_unit()` 补齐,擦除范围按擦除单元补齐。
- 状态映射:空白 Flash 返回 `NotReady`,校验和不符返回 `ChecksumError`,版本、条目数或名字哈希对不上或条目值是 NaN 返回 `InvalidArgument`。
- 参数集合变了之后旧的镜像会被整幅拒绝,应用需要重新 `save()`。

## 验证

- 主机测试覆盖登记校验、钳位、按名字查找、断电恢复、镜像损坏、名字不匹配与镜像含 NaN。
- 板上验证:改写参数后断电重启,值从 Flash 恢复;越界写入被钳位到 `min` / `max`。
