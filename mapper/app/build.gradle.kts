plugins {
    id("com.android.application")
}

android {
    namespace = "no.mappedchristmas.mapper"
    compileSdk = 36

    defaultConfig {
        applicationId = "no.mappedchristmas.mapper"
        minSdk = 29
        targetSdk = 36
        versionCode = 3
        versionName = "1.2"
        ndk { abiFilters += "arm64-v8a" }
        externalNativeBuild {
            cmake { cppFlags += "-O2" }
        }
    }
    externalNativeBuild {
        cmake { path = file("src/main/cpp/CMakeLists.txt") }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
}

dependencies {
    // USB serial to the ESP32 (CH340, CP210x, FTDI, ...): flashing and setup over the cable. MIT licence.
    implementation("com.github.mik3y:usb-serial-for-android:3.8.1")

    // JVM unit tests (no device): the ESP32 ROM loader protocol, the flasher against a simulated
    // ESP32, the firmware manifest. org.json: the real implementation (android.jar only has stubs).
    testImplementation("junit:junit:4.13.2")
    testImplementation("org.json:json:20240303")
}
