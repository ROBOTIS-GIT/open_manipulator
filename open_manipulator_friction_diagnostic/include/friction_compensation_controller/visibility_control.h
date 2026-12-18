// Copyright 2017 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Modified for OMY friction controller symbol visibility.
#ifndef FRICTION_COMPENSATION_CONTROLLER__VISIBILITY_CONTROL_H_
#define FRICTION_COMPENSATION_CONTROLLER__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define GRAVITY_COMPENSATION_CONTROLLER_EXPORT __attribute__((dllexport))
#define GRAVITY_COMPENSATION_CONTROLLER_IMPORT __attribute__((dllimport))
#else
#define GRAVITY_COMPENSATION_CONTROLLER_EXPORT __declspec(dllexport)
#define GRAVITY_COMPENSATION_CONTROLLER_IMPORT __declspec(dllimport)
#endif
#ifdef GRAVITY_COMPENSATION_CONTROLLER_BUILDING_DLL
#define GRAVITY_COMPENSATION_CONTROLLER_PUBLIC GRAVITY_COMPENSATION_CONTROLLER_EXPORT
#else
#define GRAVITY_COMPENSATION_CONTROLLER_PUBLIC GRAVITY_COMPENSATION_CONTROLLER_IMPORT
#endif
#define GRAVITY_COMPENSATION_CONTROLLER_PUBLIC_TYPE GRAVITY_COMPENSATION_CONTROLLER_PUBLIC
#define GRAVITY_COMPENSATION_CONTROLLER_LOCAL
#else
#define GRAVITY_COMPENSATION_CONTROLLER_EXPORT __attribute__((visibility("default")))
#define GRAVITY_COMPENSATION_CONTROLLER_IMPORT
#if __GNUC__ >= 4
#define GRAVITY_COMPENSATION_CONTROLLER_PUBLIC __attribute__((visibility("default")))
#define GRAVITY_COMPENSATION_CONTROLLER_LOCAL __attribute__((visibility("hidden")))
#else
#define GRAVITY_COMPENSATION_CONTROLLER_PUBLIC
#define GRAVITY_COMPENSATION_CONTROLLER_LOCAL
#endif
#define GRAVITY_COMPENSATION_CONTROLLER_PUBLIC_TYPE
#endif

#endif  // FRICTION_COMPENSATION_CONTROLLER__VISIBILITY_CONTROL_H_
