# 代码命名规范

后续新增或修改代码时，变量和函数统一采用 Arduino 风格的小驼峰命名（lowerCamelCase），名称要简短、易懂，能直接表达用途。

## 函数命名

- 使用“模块名 + 动作”的形式，首字母小写，后续单词首字母大写。
- 模块名中的数字保留，例如 `as5600`。
- 优先使用常见动作词，例如 `init`、`get`、`set`、`read`、`update`。
- 避免下划线、无意义缩写和冗长名称。

```c
void as5600Init(void);
float as5600GetShaftAngle(void);
void motorSetSpeed(float targetSpeed);
void focUpdate(void);
```

## 变量命名

- 使用小驼峰命名，优先选择简短、明确的英文单词。
- 不添加类型前缀，例如 `f`、`u16`、`p`。
- 必要时添加模块名或单位，避免歧义。
- 循环下标等局部变量可以使用 `i`、`j` 等常见短名称。

```c
float shaftAngle;
float targetSpeed;
float busVoltage;
uint16_t as5600RawAngle;
uint32_t sampleTimeUs;
```

## 适用范围

上述规范适用于后续新增或修改的自定义变量和函数。已有代码按需逐步统一；第三方库、STM32 HAL 和自动生成代码保留原有命名，以兼容其接口及代码生成工具。
