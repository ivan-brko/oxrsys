// SPDX-License-Identifier: MPL-2.0

import java.io.File

plugins {
    id("com.android.application")
}

fun findOxrsysVersionFile(): File {
    return generateSequence(rootProject.projectDir) { it.parentFile }
        .map { File(it, "config/OXRSysVersion.xcconfig") }
        .firstOrNull { it.isFile }
        ?: rootProject.file("../../config/OXRSysVersion.xcconfig")
}

val oxrsysVersionFile = findOxrsysVersionFile()
require(oxrsysVersionFile.isFile) {
    "OXRSys version config is missing at ${oxrsysVersionFile.path}"
}
val oxrsysVersionConfig = oxrsysVersionFile.readLines()
    .map { it.substringBefore("//").trim() }
    .filter { it.contains("=") }
    .associate {
        val parts = it.split("=", limit = 2)
        parts[0].trim() to parts[1].trim()
    }
val oxrsysVersion = oxrsysVersionConfig["OXRSYS_VERSION"]
    ?: error("OXRSYS_VERSION is missing from ${oxrsysVersionFile.path}")
require(Regex("""\d+\.\d+\.\d+""").matches(oxrsysVersion)) {
    "OXRSYS_VERSION must use MAJOR.MINOR.PATCH in ${oxrsysVersionFile.path}"
}
val oxrsysBuild = oxrsysVersionConfig["OXRSYS_BUILD"]?.toIntOrNull()
    ?: error("OXRSYS_BUILD must be an integer in ${oxrsysVersionFile.path}")


val releaseSigning = mapOf(
    "STORE_FILE" to providers.environmentVariable("OXRSYS_ANDROID_STORE_FILE").orNull,
    "STORE_PASSWORD" to providers.environmentVariable("OXRSYS_ANDROID_STORE_PASSWORD").orNull,
    "KEY_ALIAS" to providers.environmentVariable("OXRSYS_ANDROID_KEY_ALIAS").orNull,
    "KEY_PASSWORD" to providers.environmentVariable("OXRSYS_ANDROID_KEY_PASSWORD").orNull,
)
val hasAnyReleaseSigning = releaseSigning.values.any { !it.isNullOrEmpty() }
val hasAllReleaseSigning = releaseSigning.values.all { !it.isNullOrEmpty() }
if (hasAnyReleaseSigning && !hasAllReleaseSigning) {
    throw GradleException(
        "Set all four OXRSYS_ANDROID_STORE_FILE, OXRSYS_ANDROID_STORE_PASSWORD, " +
            "OXRSYS_ANDROID_KEY_ALIAS, and OXRSYS_ANDROID_KEY_PASSWORD variables or leave all unset."
    )
}

// Lab build for measuring (-PoxrsysLab=true): own application id and name, so that it installs beside the normal app.
val stockApplicationId = "net.demonixis.oxrsys.android"

fun labSwitch(name: String): Boolean {
    val value = providers.gradleProperty(name).orElse("false").get()
    return value.toBooleanStrictOrNull() ?: error("$name must be true or false, not '$value'")
}

val oxrsysLab = labSwitch("oxrsysLab")
// Also lets an order file replace the headset's poses by a path (-PoxrsysLabMotion=true). Own id and name again.
val oxrsysLabMotion = labSwitch("oxrsysLabMotion")
require(oxrsysLab || !oxrsysLabMotion) {
    "oxrsysLabMotion needs oxrsysLab=true: the normal app must not contain the path"
}
val clientApplicationId = providers.gradleProperty("oxrsysApplicationId")
    .orElse(if (oxrsysLabMotion) "$stockApplicationId.labdev"
            else if (oxrsysLab) "$stockApplicationId.labdevplain" else stockApplicationId).get()
val clientLabel = if (oxrsysLabMotion) "OXRSys LAB MOTION"
    else if (oxrsysLab) "OXRSys Lab $oxrsysVersion" else "@string/app_name"
// Lab builds ask for 90 Hz already when the session is created: starting at 72 Hz, the switch to 90 Hz can come too late
// for the first connection. The normal app keeps the default of upstream.
val preferredDisplayRefreshRateHz =
    providers.gradleProperty("oxrsysAndroidDisplayRefreshRateHz").orElse(if (oxrsysLab) "90" else "72")
require(!oxrsysLab || clientApplicationId.startsWith("$stockApplicationId.lab")) {
    "A lab build must not use the application id '$clientApplicationId': it could replace the normal app. " +
        "Use $stockApplicationId.lab..."
}

android {
    namespace = "net.demonixis.oxrsys.android"
    compileSdk = 35

    lint {
        abortOnError = false
    }

    defaultConfig {
        applicationId = clientApplicationId
        manifestPlaceholders["oxrsysLabel"] = clientLabel
        // Lab builds run in 3DOF too (lab word allow3dof): with headtracking required, Horizon parks the launch of a
        // headset that woke in 3DOF behind its "tracking lost" dialog. The normal app keeps requiring it.
        manifestPlaceholders["oxrsysHeadtrackingRequired"] = if (oxrsysLab) "false" else "true"
        minSdk = 29          // Quest 1 minimum
        targetSdk = 32       // Meta recommends targetSdk 32 for Quest
        versionCode = oxrsysBuild
        versionName = oxrsysVersion

        ndk {
            abiFilters += "arm64-v8a"  // Quest/Pico are all arm64
        }

        externalNativeBuild {
            cmake {
                arguments += listOf(
                    "-DANDROID_STL=c++_shared",
                    "-DANDROID_PLATFORM=android-29",
                    "-DOXRSYS_BUILD=$oxrsysBuild",
                    "-DOXRSYS_PREFERRED_DISPLAY_REFRESH_RATE_HZ=${preferredDisplayRefreshRateHz.get()}",
                    "-DOXRSYS_LAB=${if (oxrsysLab) "ON" else "OFF"}",
                    "-DOXRSYS_LAB_MOTION=${if (oxrsysLabMotion) "ON" else "OFF"}",
                    "-DOXRSYS_ANDROID_APP_ID=$clientApplicationId"
                )
                // A local checkout of the OpenXR SDK instead of a download (-PoxrsysOpenXrSource=/path).
                providers.gradleProperty("oxrsysOpenXrSource").orNull?.let {
                    arguments += listOf("-DFETCHCONTENT_SOURCE_DIR_OPENXR=$it", "-DFETCHCONTENT_FULLY_DISCONNECTED=ON")
                }
                // At most N compiles and links at once in the native build (-PoxrsysNativeJobs=N); --max-workers does
                // not reach the NDK's ninja.
                providers.gradleProperty("oxrsysNativeJobs").orNull?.let {
                    require((it.toIntOrNull() ?: 0) > 0) { "oxrsysNativeJobs must be a positive whole number, not '$it'" }
                    arguments += listOf("-DCMAKE_JOB_POOLS=native=$it", "-DCMAKE_JOB_POOL_COMPILE=native",
                                        "-DCMAKE_JOB_POOL_LINK=native")
                }
            }
        }
    }

    if (hasAllReleaseSigning) {
        signingConfigs {
            create("release") {
                storeFile = file(releaseSigning.getValue("STORE_FILE")!!)
                storePassword = releaseSigning.getValue("STORE_PASSWORD")
                keyAlias = releaseSigning.getValue("KEY_ALIAS")
                keyPassword = releaseSigning.getValue("KEY_PASSWORD")
            }
        }
    }

    buildTypes {
        debug {
            isDebuggable = true
            externalNativeBuild {
                cmake {
                    arguments += listOf(
                        "-DOXRSYS_ANDROID_BUILD_PROFILE=Debug",
                        "-DOXRSYS_ANDROID_STABLE_RELEASE=OFF"
                    )
                }
            }
        }
        release {
            isMinifyEnabled = false
            isDebuggable = !hasAllReleaseSigning
            signingConfig = if (hasAllReleaseSigning) {
                signingConfigs.getByName("release")
            } else {
                signingConfigs.getByName("debug") // Use debug key for sideloading
            }
            externalNativeBuild {
                cmake {
                    arguments += listOf(
                        "-DOXRSYS_ANDROID_BUILD_PROFILE=ReleaseStable",
                        "-DOXRSYS_ANDROID_STABLE_RELEASE=ON"
                    )
                }
            }
        }
        create("optimizedRelease") {
            isMinifyEnabled = false
            isDebuggable = false
            signingConfig = signingConfigs.getByName("debug")
            matchingFallbacks += listOf("release")
            externalNativeBuild {
                cmake {
                    arguments += listOf(
                        "-DOXRSYS_ANDROID_BUILD_PROFILE=OptimizedRelease",
                        "-DOXRSYS_ANDROID_STABLE_RELEASE=OFF"
                    )
                }
            }
        }
    }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1+"
        }
    }

    // Quest apps are landscape-only, no need for portrait resources
    packaging {
        jniLibs {
            useLegacyPackaging = true
        }
    }
}

dependencies {
    // OpenXR loader is built from source via CMake FetchContent.
    // The critical manifest entries (permissions + queries) that the AAR normally
    // provides via manifest merger are added manually in AndroidManifest.xml.
}
