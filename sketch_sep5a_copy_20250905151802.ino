#include <DynamixelWorkbench.h> // Подключение библиотеки для управления сервоприводами Dynamixel и камерой

// Настройки для плоско-параллельного манипулятора
#if defined(OPENCM904)
  #define DEVICE_NAME "3" // Порт Serial3 (USART3) для OpenCM 485EXP
#elif defined(OPENCR)
  #define DEVICE_NAME ""  // Пустое имя порта для OpenCR
#endif   

#define BAUDRATE      1000000 // Скорость передачи данных по шине Dynamixel (1 Мбит/с)
#define CAM_ID        51      // Идентификатор камеры слежения на шине Dynamixel
#define MAX_BLOBS     5       // Максимальное количество блобов, обрабатываемых камерой
#define MAX_MOTORS    6       // Максимальное количество моторов для сканирования
#define MIN_MOTORS    3       // Минимальное количество моторов (ID 2, 3, 4 для осей X и Y)
#define STEP_ANGLE    2       // Шаг перемещения сервопривода в градусах (2°)
#define CENTER_X      160     // X-координата центра кадра камеры (для разрешения 320x240)
#define CENTER_Y      120     // Y-координата центра кадра камеры (для разрешения 320x240)
#define THRESHOLD_X   20      // Порог по X для центральной зоны (±10 пикселей)
#define THRESHOLD_Y   20      // Порог по Y для центральной зоны (±10 пикселей)

// Глобальные переменные
DynamixelWorkbench dxl_wb; // Объект для работы с библиотекой DynamixelWorkbench
int degree_coeff = 1023 / 300; // Коэффициент пересчёта градусов в условные единицы (1023 единиц = 300°)
uint8_t scanned_id[MAX_MOTORS]; // Массив для хранения ID обнаруженных моторов
uint8_t dxl_cnt = 0;           // Счётчик обнаруженных моторов
uint8_t range = 10;           // Диапазон ID для сканирования (0–10)
bool result = false;           // Флаг для проверки успешности операций
int pos_x = 30 * degree_coeff; // Начальная позиция мотора ID 1 (180° в условных единицах, ось X)
int pos_y = 0 * degree_coeff; // Начальная позиция моторов ID 2 и ID 3 (180° в условных единицах, ось Y)

// Структура для хранения данных о блобе
struct Blob {
  uint8_t type;                // Тип обнаруженного объекта
  uint16_t cx = 100-180, cy = 20-40;             // Координаты центра объекта по осям X и Y
};

void setup()
{
  dxl_wb.goalPosition(5, (int32_t) 200);
  Serial.begin(57600);         // Инициализация последовательного порта для вывода отладочной информации (57600 бод)
  while(!Serial);              // Ожидание открытия Serial Monitor
  const char *log = NULL;      // Указатель для хранения сообщений об ошибках

  // Инициализация шины Dynamixel
  result = dxl_wb.init(DEVICE_NAME, BAUDRATE, &log); // Инициализация порта и скорости связи
  if (result == false) {       // Проверка успешности инициализации
    Serial.println(log);       // Вывод сообщения об ошибке
    Serial.println("Не удалось инициализировать Dynamixel");
    while(1);                  // Остановка программы при ошибке
  } else {
    Serial.print("Успешная инициализация на скорости: ");
    Serial.println(BAUDRATE);  // Подтверждение успешной инициализации
  }

  // Сканирование моторов на шине Dynamixel
  Serial.println("Ожидание сканирования...");
  result = dxl_wb.scan(scanned_id, &dxl_cnt, range, &log); // Поиск моторов в диапазоне ID 0–100
  if (result == false) {       // Проверка успешности сканирования
    Serial.println(log);       // Вывод сообщения об ошибке
    Serial.println("Не удалось выполнить сканирование");
    while(1);                  // Остановка программы при ошибке
  } else {
    Serial.print("Найдено моторов: ");
    Serial.println(dxl_cnt);   // Вывод количества обнаруженных моторов

    // Проверка количества моторов
    if (dxl_cnt < MIN_MOTORS || dxl_cnt > MAX_MOTORS) { // Проверка диапазона 3–6 моторов
      Serial.print("Ошибка: найдено ");
      Serial.print(dxl_cnt);
      Serial.println(" моторов. Требуется от 3 до 6 моторов.");
      while(1);                // Остановка программы при ошибке
    }

    // Вывод информации о найденных моторах
    for (int cnt = 0; cnt < dxl_cnt; cnt++) { // Цикл по всем найденным моторам
      Serial.print("ID: ");
      Serial.print(scanned_id[cnt]); // Вывод ID мотора
      Serial.print(" Модель: ");
      Serial.println(dxl_wb.getModelName(scanned_id[cnt])); // Вывод модели мотора
    }
  }

  // Проверка наличия моторов ID 2, ID 3 и ID 4
  bool id2_found = false, id3_found = false, id4_found = false, cam_found = false; // Флаги для проверки наличия моторов
  for (int i = 0; i < dxl_cnt; i++) { // Цикл по найденным моторам
    if (scanned_id[i] == 2) id2_found = true ;
      if (scanned_id[i] == 3) id3_found = true;
      if (scanned_id[i] == 4) id4_found = true;
      if (scanned_id[i] == CAM_ID) cam_found = true;
  }
  
  if (!id2_found  !id3_found  !id4_found) { // Если отсутствует хотя бы один мотор
    Serial.println("Ошибка: моторы с ID 2, 3 или 4 не найдены для управления манипулятором");
    while(1);                  // Остановка программы
  }
  // Настройка режима управления позицией и включение крутящего момента
  for (int cnt = 0; cnt < dxl_cnt; cnt++) for (int cnt = 0; cnt < dxl_cnt; cnt++) {
      if (scanned_id[cnt] != CAM_ID) { // Исключаем камеру из настройки
    result = dxl_wb.setPositionControlMode(scanned_id[cnt], &log); // Установка режима управления позицией
    if (result == false) {   // Проверка успешности настройки
      Serial.print("Не удалось настроить режим управления позицией для ID ");
      Serial.println(scanned_id[cnt]);
      Serial.println(log);
      while(1);              // Остановка программы при ошибке
    }

    result = dxl_wb.torqueOn(scanned_id[cnt], &log); // Включение крутящего момента
    if (result == false) {   // Проверка успешности включения
      Serial.print("Не удалось включить крутящий момент для ID ");
      Serial.println(scanned_id[cnt]);
      Serial.println(log);
      while(1);              // Остановка программы при ошибке
    } else {
      Serial.print("Режим управления позицией и крутящий момент включены для ID ");
      Serial.println(scanned_id[cnt]); // Подтверждение успешной настройки
    }
  }

  // Проверка наличия камеры
  while (!dxl_wb.ping(CAM_ID)) { // Проверка связи с камерой (ID 51)
    Serial.println("Ожидание TrackingCam...");
    delay(500);                  // Задержка 500 мс перед следующей попыткой
  }
  Serial.println("TrackingCam найдена!"); // Подтверждение обнаружения камеры
  dxl_wb.goalVelocity(2,(int32_t) 20);
  dxl_wb.goalVelocity(3,(int32_t) 20);
  dxl_wb.goalVelocity(4,(int32_t) 20);
  dxl_wb.goalVelocity(5,(int32_t) 20);
  dxl_wb.goalVelocity(6,(int32_t) 20);
  
  // Установка начальных позиций для моторов
  dxl_wb.goalPosition(2, pos_x); // Установка начальной позиции для мотора ID 2 (ось X, 180°)
  dxl_wb.goalPosition(3, pos_y); // Установка начальной позиции для мотора ID 3 (ось Y, 180°)
  dxl_wb.goalPosition(4,pos_y); // Установка начальной позиции для мотора ID 4 (ось Y, 180°, синхронно с ID 2)

  delay(2000);                   // Задержка 2 секунды для стабилизации системы
  Serial.println("Камера на манипуляторе наводится на центр объекта (ID 2: ось X, ID 3 и 4: ось Y)");
}}

void loop() {
  // Чтение данных о блобах с камеры
  Blob blobs[MAX_BLOBS];     // Массив для хранения данных о блобах (до 5 объектов)
  int n = 0;                 // Счётчик обнаруженных блобов
  for (int i = 0; i < MAX_BLOBS; i++) { // Цикл для обработки до 5 блобов
    uint32_t resp[16];       // Буфер для хранения данных с регистров камеры
    if (!dxl_wb.readRegister(CAM_ID, 16 + i * 16, 16, resp)) break; // Считывание 16 байт с адреса 16 + i*16
    int idx = 0;             // Индекс для доступа к данным в буфере
    blobs[i].type = resp[idx++]; // Извлечение типа блоба
    if (blobs[i].type == 0xFF) break; // Прерывание цикла, если нет данных о блобе (0xFF)