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
        versionCode = 5
        versionName = "0.5"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    // Программы расчёта лежат как lib*.so и должны распаковываться на диск: запускать их можно
    // только из папки библиотек приложения.
    packaging {
        jniLibs {
            useLegacyPackaging = true
        }
    }

    buildTypes {
        getByName("release") {
            isMinifyEnabled = false
        }
    }
}
