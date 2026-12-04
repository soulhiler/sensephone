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
        versionCode = 26
        versionName = "0.26"
        // для «О программе»: код сборки (коммит) и время сборки
        val sha = (System.getenv("GITHUB_SHA") ?: "").take(7).ifEmpty { "local" }
        buildConfigField("String", "BUILD_SHA", "\"$sha\"")
        buildConfigField("long", "BUILD_TIME", "${System.currentTimeMillis()}L")
        ndk {
            abiFilters += listOf("arm64-v8a")
        }
        externalNativeBuild {
            cmake {
                arguments += listOf("-DANDROID_STL=c++_static")
            }
        }
    }

    // своя живая модель (C++). Версии NDK и CMake берутся те, что стоят на сборочной машине.
    System.getenv("SCAN3D_NDK")?.let { ndkVersion = it }
    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            System.getenv("SCAN3D_CMAKE")?.let { version = it }
        }
    }

    buildFeatures {
        buildConfig = true
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    // Постоянный ключ подписи из сборки на GitHub: обновления ставятся поверх, без удаления.
    signingConfigs {
        getByName("debug") {
            val ks = System.getenv("SCAN3D_KEYSTORE")
            if (ks != null && file(ks).exists()) {
                storeFile = file(ks)
                storePassword = "android"
                keyAlias = "androiddebugkey"
                keyPassword = "android"
            }
        }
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
