#pragma once
#include <Arduino.h>
#include <Servo.h>
#include "Pins.h"   // largeSV_PIN = 8, linkSV_PIN = 9, bucketSV_PIN = 10

struct Pose {
  int large;
  int link;
  int bucket;
};

// ---- EDIT THESE ----
Pose HOME      = {150, 130, 180};
Pose PICKUP    = { 15, 110,   0};
Pose DROP      = { 50, 115, 0};
Pose FINALDROP = {100, 115,   0};
Pose START     = {150, 130,   0};   // kept: mainRobot.ino still uses moveOut(START)
// --------------------

Servo largeSV;
Servo linkSV;
Servo bucketSV;

int largePos, linkPos, bucketPos;

void moveSlow(Servo &s, int &pos, int to, int stepDelay) {
  int dir = (to > pos) ? 1 : -1;
  while (pos != to) {
    pos += dir;
    s.write(pos);
    delay(stepDelay);
  }
}

void servoRelease(Servo &s, int pin) {
  s.detach();
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);   // no pulses at all, guaranteed
}

// Going out: link first, then base, then bucket
void moveOut(Pose p) {
  moveSlow(linkSV,   linkPos,   p.link,   15);
  moveSlow(largeSV,  largePos,  p.large,  10);
  moveSlow(bucketSV, bucketPos, p.bucket, 5);
}

// Coming home: bucket, tuck link, THEN lift base (easiest on base servo)
void moveHome(Pose p) {
  moveSlow(bucketSV, bucketPos, p.bucket, 5);
  moveSlow(linkSV,   linkPos,   p.link,   15);
  moveSlow(largeSV,  largePos,  p.large,  20);
}

void armInit() {
  largePos  = HOME.large;
  linkPos   = HOME.link;
  bucketPos = HOME.bucket;

  largeSV.write(largePos);
  linkSV.write(linkPos);
  bucketSV.write(bucketPos);

  largeSV.attach(largeSV_PIN);
  linkSV.attach(linkSV_PIN);
  bucketSV.attach(bucketSV_PIN);

  delay(1000);
}

void boxdrop(Pose p){
  moveSlow(largeSV,  largePos,  p.large,  20);
  moveSlow(linkSV,   linkPos,   p.link,   15);
  moveSlow(bucketSV, bucketPos, p.bucket, 5);
}


void armToPickup() {
  moveOut(PICKUP);
}

void armToHome() {
  moveHome(HOME);
}