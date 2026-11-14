import argparse
import os
from getpass import getpass
from pathlib import Path

import requests

API_URL = "https://my-api.plantnet.org/v2/identify/all"


def identify_plant(image_path, api_key):
    image_types = {
        ".jpg": "image/jpeg",
        ".jpeg": "image/jpeg",
        ".png": "image/png",
    }
    image_type = image_types.get(image_path.suffix.lower())
    if image_type is None:
        raise ValueError("Use a JPG or PNG image.")

    with image_path.open("rb") as image:
        response = requests.post(
            API_URL,
            params={"api-key": api_key, "nb-results": 3},
            files={"images": (image_path.name, image, image_type)},
            data={"organs": "auto"},
            timeout=(10, 30),
        )

    if response.status_code == 404:
        return []

    if response.status_code in (401, 403):
        raise ValueError("Check your Pl@ntNet API key and account access.")

    if response.status_code == 429:
        raise ValueError("Request limit reached. Try again later.")

    if not response.ok:
        raise ValueError(f"Pl@ntNet returned HTTP {response.status_code}.")

    return response.json().get("results", [])


def main():
    parser = argparse.ArgumentParser(description="Identify a plant from a photo.")
    parser.add_argument("image", type=Path, help="Path to a JPG or PNG image")
    args = parser.parse_args()

    if not args.image.is_file():
        parser.error(f"Image not found: {args.image}")

    api_key = (os.getenv("PLANTNET_API_KEY") or getpass("Pl@ntNet API key: ")).strip()
    if not api_key:
        parser.error("An API key is required.")

    try:
        results = identify_plant(args.image, api_key)
    except requests.RequestException:
        parser.exit(1, "Could not reach Pl@ntNet. Check your connection.\n")
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")

    if not results:
        print("No species found. Try a clearer photo of the leaf or flower.")
        return

    for rank, result in enumerate(results, start=1):
        species = result["species"]
        scientific_name = species["scientificNameWithoutAuthor"]
        common_names = ", ".join(species.get("commonNames", [])[:2])
        print(f"{rank}. {scientific_name} | Match score: {result['score']:.1%}")
        if common_names:
            print(f"   Common names: {common_names}")


if __name__ == "__main__":
    main()