#include <FS.h>
#include <SD_MMC.h>

void testMapFile();

void setup() {
  Serial.begin(115200);
  delay(1000);

  SD_MMC.setPins(39, 38, 40);  // CLK, CMD, D0

  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println("SD initialization failed");
    return;
  }

  Serial.println("SD initialized");

  testMapFile();
}

void loop() {
}

void testMapFile() {
  File file = SD_MMC.open("/maps/kansai_map.bin", FILE_READ);

  if (!file) {
    Serial.println("ERROR: map.bin not found");
    return;
  }

  char header[5] = {0};
  file.readBytes(header, 4);

  if (strcmp(header, "MAP1") != 0) {
    Serial.println("ERROR: Invalid map file");
    file.close();
    return;
  }

  uint32_t roadCount = 0;
  file.read((uint8_t*)&roadCount, sizeof(roadCount));

  Serial.println("Map file OK");

  Serial.print("Roads: ");
  Serial.println(roadCount);

  Serial.print("File size: ");
  Serial.print(file.size() / 1024.0 / 1024.0);
  Serial.println(" MB");

  file.close();
}