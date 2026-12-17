#include "appswitch.h"

#include <inttypes.h>
#include <string.h>
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"

static const char *TAG = "appswitch";

static const esp_partition_t *find(const char *project)
{
    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_APP,
                                                     ESP_PARTITION_SUBTYPE_ANY, NULL);
    const esp_partition_t *found = NULL;
    for (; it && !found; it = esp_partition_next(it)) {
        const esp_partition_t *p = esp_partition_get(it);
        esp_app_desc_t d;
        if (esp_ota_get_partition_description(p, &d) == ESP_OK &&
            strncmp(d.project_name, project, sizeof(d.project_name)) == 0) {
            found = p;
        }
    }
    esp_partition_iterator_release(it);
    return found;
}

bool appswitch_available(const char *project)
{
    return find(project) != NULL;
}

esp_err_t appswitch_set_next(const char *project)
{
    const esp_partition_t *p = find(project);
    if (!p) {
        ESP_LOGW(TAG, "%s is not flashed", project);
        return ESP_ERR_NOT_FOUND;
    }
    if (esp_ota_get_boot_partition() == p) {
        return ESP_OK;                  /* already selected: no flash write */
    }
    esp_err_t err = esp_ota_set_boot_partition(p);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "next boot: %s (%s)", project, p->label);
    }
    return err;
}

esp_err_t appswitch_to(const char *project)
{
    esp_err_t err = appswitch_set_next(project);
    if (err != ESP_OK) {
        return err;
    }
    ESP_LOGI(TAG, "restarting into %s", project);
    esp_restart();
    return ESP_OK;
}

void appswitch_keep_across_sleep(void)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (esp_ota_get_boot_partition() != run) {
        esp_ota_set_boot_partition(run);
    }
}

const char *appswitch_running(void)
{
    return esp_app_get_description()->project_name;
}

void appswitch_log_slots(void)
{
    const esp_partition_t *boot = esp_ota_get_boot_partition();
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_APP,
                                                     ESP_PARTITION_SUBTYPE_ANY, NULL);
    for (; it; it = esp_partition_next(it)) {
        const esp_partition_t *p = esp_partition_get(it);
        esp_app_desc_t d;
        bool ok = esp_ota_get_partition_description(p, &d) == ESP_OK;
        ESP_LOGI(TAG, "%-6s @0x%06" PRIx32 ": %s %s%s%s", p->label, p->address,
                 ok ? d.project_name : "(empty)", ok ? d.version : "",
                 p == run ? "  [running]" : "", p == boot ? "  [next boot]" : "");
    }
    esp_partition_iterator_release(it);
}
