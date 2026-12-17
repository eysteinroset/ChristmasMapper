pluginManagement {
    repositories { google(); mavenCentral(); gradlePluginPortal() }
}
dependencyResolutionManagement {
    repositories {
        google()
        mavenCentral()
        // usb-serial-for-android (MIT) is only published on JitPack.
        maven { url = uri("https://jitpack.io") }
    }
}
rootProject.name = "mapper"
include(":app")
