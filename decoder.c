#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
const double pi = 3.14159265358979323846;

typedef struct {
    uint32_t icao;
    char callsign[9];
    int altitude;
    int verticalRate;
    double lat;
    double lon;
    double speed;
    double heading;
    int evenLat;
    int evenLon;
    int oddLat;
    int oddLon;
    int hasEven;
    int hasOdd;
    int hasCallSign;
    int hasAltitude;
    int hasPosition;
    int hasVelocity;
} Aircraft;

void computeMagnitude(uint8_t IQ[], float loudness[], int numSamples){
    for (int k = 0; k < numSamples; k++) {
        float I = IQ[k * 2] - 127.5f;
        float Q = IQ[k * 2 + 1] - 127.5f;
        float magnitude = I * I + Q * Q;
        loudness[k] = magnitude;
    }
}

int Preamble(float loudness[], int i) {
    float s0 = loudness[i + 0];
    float s2 = loudness[i + 2];
    float s7 = loudness[i + 7];
    float s9 = loudness[i + 9];
    if (s0 <= loudness[i + 1]) {
        return 0;
    }
    if (s2 <= loudness[i + 1] || s2 <= loudness[i + 3]) {
        return 0;
    }
    if (s7 <= loudness[i + 6] || s7 <= loudness[i + 8]) {
        return 0;
    }
    if (s9 <= loudness[i + 8] || s9  <= loudness[i + 10]) {
        return 0;
    }
    float high = (s0 + s2 + s7 + s9) / 4.0f;
    float low = (high) / 3.0f;
    if (loudness[i + 4] >= low) {
        return 0;
    }
    if (loudness[i + 5] >= low) {
        return 0;
    }
    if (loudness[i + 11] >= low) {
        return 0;
    }
    if (loudness[i + 12] >= low) {
        return 0;
    }
    if (loudness[i + 13] >= low) {
        return 0;
    }
    if (loudness[i + 14] >= low) {
        return 0;
    }
    return 1;
}


int findOrAddAircraft(Aircraft *fleet, int *planeCount, uint32_t icao) {
    for (int i = 0; i < *planeCount; i++) {
        if (fleet[i].icao == icao) {
            return i;
        }  
    }
    if (*planeCount < 100) {
        fleet[*planeCount].icao = icao;
        int newIndex = *planeCount;
        (*planeCount)++;
        return newIndex;
    }

    return -1;

}

int getCprLonZones(double latDeg) {
    if (latDeg == 0) {
        return 59;
    }
    if (fabs(latDeg) >= 87) {
        return 1;
    }
    double latRed = latDeg * (pi/180.0);
    double numerator = 1.0 - cos(pi/30.0);
    double cosLat = cos(latRed);
    double denominator = cosLat * cosLat;
    double innerVal = 1 - (numerator/denominator);
    double result = (2.0 * pi) / acos(innerVal);
    return (int)floor(result);
}

int decodeCprGlobal(uint32_t cprLatEven, uint32_t cprLatOdd, uint32_t cprLonEven, uint32_t cprLonOdd, double *outLat, double *outLon) {
    double latCprEven = cprLatEven /  131072.0;
    double latCprOdd = cprLatOdd / 131072.0;

    int latIndex = (int)floor(59 * latCprEven - 60 * latCprOdd + 0.5);

    double dLatOdd = 360.0 / 59.0;
    int modOdd = ((latIndex % 59) + 59) % 59;
    double latOdd = dLatOdd * (modOdd + latCprOdd);

    if (latOdd >= 270.0) {
        latOdd -= 360.0;
    }
    
    double dLatEven = 360.0 / 60.0;
    int modEven = ((latIndex % 60) + 60) % 60;
    double latEven = dLatEven * (modEven + latCprEven);

    if (latEven >= 270.0) {
        latEven -= 360.0;
    }
    printf("Latitude: %.6f\n", latEven);

    int nlEven = getCprLonZones(latEven);
    int nlOdd = getCprLonZones(latOdd);

    if (nlEven != nlOdd) {
        printf("Zone mismatch\n");
        return 0;
    }
    double lonCprEven = cprLonEven /  131072.0;
    double lonCprOdd = cprLonOdd / 131072.0;
    int lonIndex = (int)floor(lonCprEven * (nlEven - 1) - lonCprOdd * nlEven + 0.5);
    double dLon = (360.0/nlEven);
    int modLon =((lonIndex % nlEven) + nlEven) % nlEven;
    double lon = dLon * (modLon + lonCprEven);
    if (lon >= 180.0) {
        lon -= 360.0;
    }
    printf("Longitude: %.6f\n", lon);
    *outLat = latEven;
    *outLon = lon;
    return 1;
}

int checkCRC(uint8_t *testPacket) {
    uint32_t crc = 0;
    uint32_t poly = 0xFFF409;
    for (int i = 0; i < 11; i++) {
        crc ^= ((uint32_t)testPacket[i] << 16);
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x800000) {
                crc = (crc << 1) ^ poly;
            }
            else {
                crc = crc << 1;
            }
            crc &= 0xFFFFFF;
        
        }
    } 
    uint32_t packetCrc = ((uint32_t)testPacket[11] << 16) | ((uint32_t)testPacket[12] << 8) | (uint32_t)testPacket[13];
    return (crc == packetCrc);

}

void processPacket(uint8_t *packet, Aircraft *fleet, int *planeCount) {
    uint8_t downLinkFormat = packet[0] >> 3;
    if (checkCRC(packet) == 1) {
        if (downLinkFormat == 17) {
            uint32_t icaoAddress = (uint32_t) packet[1] << 16 | (uint32_t) packet[2] << 8| (uint32_t) packet[3];
            int idx = findOrAddAircraft(fleet, planeCount, icaoAddress);
            if (idx == -1) {
                return;
            }
            printf("ICAO Address: %06X\n", icaoAddress);

            uint8_t typeCode = packet[4] >> 3;

            if (typeCode >= 1 && typeCode <= 4){
                fleet[idx].hasCallSign = 1;
                const char charset[] = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
                uint64_t callSignBits = (uint64_t) packet[5] << 40 | (uint64_t) packet[6] << 32 | (uint64_t) packet[7] << 24 | (uint64_t) packet[8] << 16 | (uint64_t) packet[9] << 8 | (uint64_t) packet[10];

                for (int i = 0; i < 8; i++) {
                    uint8_t charIndex = (callSignBits >> (42 - (i * 6))) & 0x3F;
                    fleet[idx].callsign[i] = charset[charIndex];
                }
                fleet[idx].callsign[8] = '\0';
                printf("Callsign: %s\n", fleet[idx].callsign);
            }
            else if (typeCode >= 9 && typeCode <= 18){
                fleet[idx].hasAltitude = 1;
                uint16_t altitude = (uint16_t) packet[5] << 4 | (uint16_t) packet[6] >> 4;
                uint8_t qBit = (altitude >> 4) & 1;

                if (qBit == 1) {
                    uint16_t altNumber = ((altitude >> 5) << 4) | (altitude & 0x0F);
                    int altitudeFeet = (altNumber * 25) - 1000;
                    fleet[idx].altitude = altitudeFeet;
                    printf("Altitude: %d ft\n", fleet[idx].altitude);
                }
                else {
                    printf("Altitude: 100-ft encoding (unsupported)\n");
                }
                uint8_t cprFormat = (packet[6] >> 2) & 1;
                uint32_t cprLat = ((uint32_t) packet[6] & 3) << 15 | (uint32_t) packet[7] << 7 | packet[8] >> 1;
                uint32_t cprLon = ((uint32_t) packet[8] & 1) << 16 | (uint32_t) packet[9] << 8 | (uint32_t) packet[10];
                printf("CPR Format: %u\n", cprFormat);
                printf("CPR Lat: %u\n", cprLat);
                printf("CPR Lon: %u\n", cprLon);
                if (cprFormat == 0) {
                    fleet[idx].evenLat = cprLat;
                    fleet[idx].evenLon = cprLon;
                    fleet[idx].hasEven = 1;
                }
                else {
                    fleet[idx].oddLat = cprLat;
                    fleet[idx].oddLon = cprLon;
                    fleet[idx].hasOdd = 1;
                }
                if (fleet[idx].hasEven && fleet[idx].hasOdd) {
                    int success = decodeCprGlobal(fleet[idx].evenLat, fleet[idx].oddLat, fleet[idx].evenLon, fleet[idx].oddLon, &fleet[idx].lat, &fleet[idx].lon);
                    if (success == 1) {
                        fleet[idx].hasPosition = 1;
                    }
                }
                

            }
            else if (typeCode == 19) {
                uint8_t subType = (uint8_t) packet[4] & 0x07;
                fleet[idx].hasVelocity = 1;
                if (subType != 1) {
                    printf("Unsupported velocity subtype\n");
                }
                else {
                    int ewDirection = (uint8_t) packet[5] >> 2 & 1;
                    int ewRaw = ((uint8_t) packet[5] & 0x03) << 8 | packet[6];
                    int nsDirection = ((uint8_t) packet[7] >> 7) & 1;
                    int nsRaw = (((uint8_t) packet[7] & 0x7F) << 3) | (((uint8_t) packet[8] >> 5) & 0x07);
                    double vEw = (double)(ewRaw - 1);
                    double vNs = (double)(nsRaw - 1);
                    if (ewDirection == 1) {
                        vEw = -vEw;
                    } 
                    if (nsDirection == 1) {
                        vNs = -vNs;
                    }
                    double velocitySpeed = sqrt(vEw * vEw + vNs * vNs);
                    double directionAngle = atan2(vEw, vNs) * (180/pi);
                    fleet[idx].speed = velocitySpeed;
                    if (directionAngle < 0) {
                        directionAngle += 360;
                    }
                    fleet[idx].heading = directionAngle;
                    printf("Speed: %.2f knots\n", velocitySpeed);
                    printf("Heading: %.2f deg\n", directionAngle);
                    int verticalRateSign = (uint8_t) packet[8] >> 3 & 1;
                    int verticalRateRaw = (((uint8_t) packet[8] & 0x07) << 6) | (((uint8_t) packet[9] >> 2) & 0x3F);
                    int verticalRateActual = (verticalRateRaw - 1) * 64;
                    if (verticalRateSign == 1) {
                        verticalRateActual = -verticalRateActual;
                    }
                    fleet[idx].verticalRate = verticalRateActual;
                    printf("Vertical Rate: %d ft/min\n", verticalRateActual);

                }
            }
            else {
                printf("Type code unsupported\n");
            }
        }
        else {
            printf("Downlink Format: Not an ADS-B message\n");
        }

    }
    else {
        printf("CRC Failed: Corrupted packet\n");
    }
}

int main(void) {
    Aircraft fleet[100] = {0};
    int planeCount = 0;
    FILE *file = fopen("capture.bin", "rb");
    if (file == NULL) {
        printf("Error: could not open capture.bin\n");
        return 1;
    }
    fseek(file, 0, SEEK_END); // Flips the bookmark to the last byte
    long fileSize = ftell(file); //Tells where the bookmark is at. Since its at the last byte then that will be the fileSize
    rewind(file); //Goes to Byte 0
    int numSamples =  fileSize / 2;
    uint8_t *rawBytes= malloc(fileSize);
    float *loudness = malloc(numSamples * sizeof(float));
    if (rawBytes == NULL || loudness == NULL) {
        printf("Out of Space\n");
        fclose(file);
        return 1;
    }
    fread(rawBytes, 1, fileSize, file);
    fclose(file);
    computeMagnitude(rawBytes, loudness, numSamples);
    free(rawBytes);
    int preambleCount = 0;
    for (int i = 0; i <= numSamples - 240; i++) {
        if (Preamble(loudness, i) == 1) {
            uint8_t packet[14] = {0};
            for (int b = 0; b < 112; b++){
                float first = loudness[i + 16 + b * 2];
                float second = loudness[i + 16 + b * 2 + 1];
                if (first > second) {
                    packet[b / 8] |= (1 << (7 - (b % 8)));
                }
            }
            processPacket(packet, fleet, &planeCount);
            preambleCount++;
        }
    }
    printf("Found %d preambles\n", preambleCount);
    free(loudness);
    // FILE *file = fopen("packets.txt", "r");
    // if (file == NULL) {
    //     printf("Error: could not open packets.txt\n");
    //     return 1;
    // }

    // char line[64];
    // while (fgets(line, sizeof(line), file) != NULL) {
    //     if (strlen(line) < 28) {
    //         continue; // skip blank or short lines
    //     }

    //     uint8_t packet[14];
    //     for (int i = 0; i < 14; i++) {
    //         unsigned int byteVal;
    //         sscanf(&line[i * 2], "%2x", &byteVal);
    //         packet[i] = (uint8_t)byteVal;
    //     }

    //     processPacket(packet, fleet, &planeCount);
    // }
    // fclose(file);

    for (int j = 0; j < planeCount; j++) {
        printf("ICAO: %06X\n", fleet[j].icao);

        if (fleet[j].hasCallSign) {
            printf("Callsign: %s\n", fleet[j].callsign);
        } else {
            printf("Callsign: ---\n");
        }

        if (fleet[j].hasAltitude) {
            printf("Altitude: %d ft\n", fleet[j].altitude);
        } else {
            printf("Altitude: ---\n");
        }

        if (fleet[j].hasPosition) {
            printf("Position: %.6f, %.6f\n", fleet[j].lat, fleet[j].lon);
        } else {
            printf("Position: ---\n");
        }

        if (fleet[j].hasVelocity) {
            printf("Speed: %.2f | Heading: %.2f | Vertical Rate: %d\n",
                   fleet[j].speed, fleet[j].heading, fleet[j].verticalRate);
        } else {
            printf("Velocity: ---\n");
        }

        printf("\n");
    }
    return 0;
}

