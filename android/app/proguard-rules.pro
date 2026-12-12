# osmdroid (map) uses reflection for its tile providers
-keep class org.osmdroid.** { *; }
-dontwarn org.osmdroid.**
