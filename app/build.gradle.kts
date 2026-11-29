plugins {
    id("com.android.application")
}

android {
    namespace = "ra.scan3d.probe"
    compileSdk = 35

    defaultConfig {
        applicationId = "ra.scan3d.probe"
        minSdk = 29
        targetSdk = 35
        versionCode = 1
        versionName = "0.1"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    buildTypes {
        getByName("release") {
            isMinifyEnabled = false
        }
    }
}
