#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
const double pi = 3.14159265358979323846;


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

void decodeCprGlobal(uint32_t cprLatEven, uint32_t cprLatOdd, uint32_t cprLonEven, uint32_t cprLonOdd) {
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
        return;
    }
    double lonCprEven = cprLonEven /  131072.0;
    double lonCprOdd = cprLonOdd / 131072.0;
    int lonIndex = (int)floor(lonCprEven * (nlEven - 1) - lonCprOdd * nlEven + 0.5);
    double dLon = (360.0/nlEven);
    int modLon =((lonIndex % nlEven) + nlEven) % nlEven;
    double lon = dLon * (modLon + lonCprEven);
    if (lon >= 180.0) {
        latEven -= 360.0;
    }
    printf("Longitude: %.6f\n", lon);
}

int checkCRC(uint8_t *packet) {
    uint32_t crc = 0;
    uint32_t poly = 0xFFF409;
    for (int i = 0; i < 11; i++) {
        crc ^= ((uint32_t)packet[i] << 16);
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
    uint32_t packetCrc = ((uint32_t)packet[11] << 16) | ((uint32_t)packet[12] << 8) | (uint32_t)packet[13];
    return (crc == packetCrc);

}

int main(void) {
    // Real DF17 ADS-B packet (14 bytes = 112 bits)! 
    // Consider this a harcoded test case
    // uint8_t testPacket[14] = {
    //     0x8D, 0x48, 0x40, 0xD6, 0x20, 0x2C, 0xC3,
    //     0x71, 0xC3, 0x2C, 0xE0, 0x57, 0x60, 0x98
    // };
    // uint8_t testPacket[14] = {
    // 0x8D, 0x40, 0x62, 0x1D, 0x58, 0xC3, 0x82,
    // 0xD6, 0x90, 0xC8, 0xAC, 0x28, 0x63, 0xA7
    // };
    // uint8_t testPacket[14] = {
    // 0x8D, 0x40, 0x62, 0x1D, 0x58, 0xC3, 0x86,
    // 0x43, 0x5C, 0xC4, 0x12, 0x69, 0x2A, 0xD6
    // };
    uint8_t testPacket[14] = { 0x8D, 0x48, 0x50, 0x20, 0x99, 0x44, 0x09, 0x94, 0x08, 0x38, 0x17, 0x5B, 0x28, 0x4F};


    uint8_t downLinkFormat = testPacket[0] >> 3;
    if (checkCRC(testPacket) == 1) {
        if (downLinkFormat == 17) {
            uint32_t icaoAddress = (uint32_t) testPacket[1] << 16 | (uint32_t) testPacket[2] << 8| (uint32_t) testPacket[3];
            printf("ICAO Address: %06X\n", icaoAddress);

            uint8_t typeCode = testPacket[4] >> 3;

            if (typeCode >= 1 && typeCode <= 4){
                const char charset[] = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
                uint64_t callSignBits = (uint64_t) testPacket[5] << 40 | (uint64_t) testPacket[6] << 32 | (uint64_t) testPacket[7] << 24 | (uint64_t) testPacket[8] << 16 | (uint64_t) testPacket[9] << 8 | (uint64_t) testPacket[10];
                char callsign[9];

                for (int i = 0; i < 8; i++) {
                    uint8_t charIndex = (callSignBits >> (42 - (i * 6))) & 0x3F;
                    callsign[i] = charset[charIndex];
                }
                callsign[8] = '\0';
                printf("Callsign: %s\n", callsign);
            }
            else if (typeCode >= 9 && typeCode <= 18){
                uint16_t altitude = (uint16_t) testPacket[5] << 4 | (uint16_t) testPacket[6] >> 4;
                uint8_t qBit = (altitude >> 4) & 1;

                if (qBit == 1) {
                    uint16_t altNumber = ((altitude >> 5) << 4) | (altitude & 0x0F);
                    int altitudeFeet = (altNumber * 25) - 1000;
                    printf("Altitude: %d ft\n", altitudeFeet);
                }
                else {
                    printf("Altitude: 100-ft encoding (unsupported)\n");
                }
                uint8_t cprFormat = (testPacket[6] >> 2) & 1;
                uint32_t cprLat = ((uint32_t) testPacket[6] & 3) << 15 | (uint32_t) testPacket[7] << 7 | testPacket[8] >> 1;
                uint32_t cprLon = ((uint32_t) testPacket[8] & 1) << 16 | (uint32_t) testPacket[9] << 8 | (uint32_t) testPacket[10];
                printf("CPR Format: %u\n", cprFormat);
                printf("CPR Lat: %u\n", cprLat);
                printf("CPR Lon: %u\n", cprLon);
                decodeCprGlobal(cprLat, 74158, cprLon, 50194);
                

            }
            else if (typeCode == 19) {
                uint8_t subType = (uint8_t) testPacket[4] & 0x07;
                if (subType != 1) {
                    printf("Unsupported velocity subtype\n");
                }
                else {
                    int ewDirection = (uint8_t) testPacket[5] >> 2 & 1;
                    int ewRaw = ((uint8_t) testPacket[5] & 0x03) << 8 | testPacket[6];
                    int nsDirection = ((uint8_t) testPacket[7] >> 7) & 1;
                    int nsRaw = (((uint8_t) testPacket[7] & 0x7F) << 3) | (((uint8_t) testPacket[8] >> 5) & 0x07);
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
                    if (directionAngle < 0) {
                        directionAngle += 360;
                    }
                    printf("Speed: %.2f knots\n", velocitySpeed);
                    printf("Heading: %.2f deg\n", directionAngle);
                    int verticalRateSign = (uint8_t) testPacket[8] >> 3 & 1;
                    int verticalRateRaw = (((uint8_t) testPacket[8] & 0x07) << 6) | (((uint8_t) testPacket[9] >> 2) & 0x3F);
                    int verticalRateActual = (verticalRateRaw - 1) * 64;
                    if (verticalRateSign == 1) {
                        verticalRateActual = -verticalRateActual;
                    }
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
    return 0;
}
