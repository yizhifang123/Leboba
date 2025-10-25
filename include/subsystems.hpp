#pragma once

#include "template/api.hpp"
#include "api.h"

extern ez::Drive chassis;

// Motors
inline pros::Motor topscore(1); //bottom front

inline pros::Motor bottomscore(2); //topfront
// inline pros::Motor topmid(10);
// inline pros::Motor topback(17);
// inline pros::Motor bottommid(-8);
// inline pros::Motor bottomback(-20);

// Piston
inline ez::Piston matchload('F'); //doinker
inline ez::Piston top('B');
inline ez::Piston bottom('A');


// Controller
inline pros::Controller master(pros::E_CONTROLLER_MASTER);