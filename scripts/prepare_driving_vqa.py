import json
from pathlib import Path
from PIL import Image
import random
from collections import defaultdict

DATA_DIR = Path("data/driving_vqa")
TRAIN_JSON = DATA_DIR / "train.json"

def split_records_by_image(
    records: list[dict],
    val_fraction: float = 0.1,
    seed: int = 3407
):
    if not 0.0 < val_fraction < 1.0:
        raise ValueError("validation fraction must be between 0 and 1")
    
    groups = defaultdict(list)

    for record in records:
        groups[record["img_filename"]].append(record)
    image_names = list(groups.keys())
    if len(image_names) < 2:
        raise ValueError("Need at least two distince images")
    rng = random.Random(seed)
    rng.shuffle(image_names)
    n_val = max(1, round(len(image_names) * val_fraction))
    n_val = min(n_val, len(image_names) - 1)

    val_names = set(image_names[:n_val])
    train_records = []
    val_records = []

    for image_name in image_names:
        if image_name in val_names:
            val_records.extend(groups[image_name])
        else:
            train_records.extend(groups[image_name])
    return train_records, val_records

def load_annotations(path: Path):
    if not path.is_file():
        raise FileNotFoundError(path)

    with path.open("r", encoding="utf-8") as file:
        data = json.load(file)
    return data

def load_image(path: Path, max_size: int = 384):
    if not path.is_file():
        raise FileNotFoundError(path)
    with Image.open(path) as image:
        rgb_image = image.convert("RGB")
        rgb_image.thumbnail((max_size, max_size))
    return rgb_image

def format_question_block(questions: str | list[str], choices: dict) -> str:
    # Case: single question
    if isinstance(questions, str):
        options = "\n".join(
            f'{letter}. {answer}'
            for letter, answer in choices.items()
        )
        return (
            f'Question: {questions}\n'
            f'Options: \n{options}'
        )
    if isinstance(questions, list) and len(questions) == 1:
        return format_question_block(questions[0], choices)
    if isinstance(questions, list) and len(questions) == 2:
        required = {"A", "B", "C","D"}
        if set(choices) != required:
            raise ValueError("Paired questions require choices A, B, C and D")
        first_options = "\n".join(
            f'{key}. {choices[key]}'
            for key in ("A", "B")
        )
        second_options = "\n".join(
            f'{key}. {choices[key]}'
            for key in ("C", "D")
        )
        return(
            f"Question 1: {questions[0]}\n"
            f"Options:\n{first_options}\n\n"
            f"Question 2: {questions[1]}\n"
            f"Options:\n{second_options}"
        )
    if isinstance(questions, list) and len(questions) > 2:
        raise ValueError("Expected one or two questions")

def convert_to_conversation(image, questions: str | list[str], choices: dict, correct_keys : list, explaination: str):
    question_block = format_question_block(questions, choices)
    is_paired = (
        isinstance(questions, list)
        and len(questions) == 2
    )
    if is_paired:
        instruction = (
            "For two questions, select at least one option from A/B "
            "for Question 1 and at least one from C/D for Question 2.\n\n"
            if isinstance(questions, list) and len(questions) == 2
            else ""
        )
    else:
        instruction = (
            "There is ONE question.\n"
            "There may be ONE or MULTIPLE correct answers.\n"
            "Evaluate EVERY available option independently.\n"
            "Include ALL correct options, even if three are correct.\n"
            "Do not assume that only one or two answers are correct.\n"
        )
    prompt = (
    "Analyze this driving theory image and answer all questions.\n"
    "Select all correct choices from the available options.\n"
    "Use visible evidence and applicable French driving rules.\n"
    "Do not invent signs, speeds, or vehicle motion.\n\n"

    "For speed questions:\n"
    "- Distinguish the maximum permitted speed from all permitted speeds.\n"
    "- If asked which speeds are permitted, assess EACH option.\n"
    "- Consider the conditions stated in the question.\n"
    "- Do not assume that only the highest permitted speed is correct.\n\n"

    "REQUIRED RESPONSE FORMAT:\n"
    "Correct answers:\n"
    "<LETTER>. <OPTION_TEXT>\n"
    "Explanation: <brief evidence-based explanation>\n\n"
    "Start your response with 'Correct answers:'.\n"
    "Use one answer line per selected option.\n"
    "Do not write an introduction or repeat the questions.\n"
    "Do not use Markdown bold formatting.\n"
    "Start your response with 'Correct answers:'.\n\n"
    f"{instruction}"
    f"{question_block}"
    )
    if not correct_keys:
        raise ValueError("Correct keys is empty")
    for key in correct_keys:
        if key not in choices:
            raise ValueError(
                f"Answer key '{key}' does not exist"
            )
    correct_answers = "\n".join(
        f'{key}. {choices[key]}'
        for key in correct_keys
    )
    response = (f'Correct answers:\n{correct_answers}\n'
                f'Explanation: {explaination}')
    conversation = [
        {
            "role": "user",
            "content" : [
                {"type" : "image", "image" : image},
                {"type" : "text", "text": prompt}
            ],
        },
        {
            "role": "assistant",
            "content" : [{"type": "text", "text": response}]
        }
    ]
    return {"messages": conversation}

def convert_record_to_conversation(image, record: dict):
    if not record:
        raise ValueError("Empty record")
    questions = record["questions"]
    choices = record["possible_answers"]
    correct_keys = record["true_answers"]
    explanation = record["explanation"]

    if not questions or not choices or not correct_keys or not explanation:
        raise ValueError("Empty field of record")
    return convert_to_conversation(image, questions, choices, correct_keys, explanation)

def main():
    raw_data = load_annotations(TRAIN_JSON)
    print("Top-level type: ", type(raw_data).__name__)
    first_record = next(iter(raw_data.values()))
    image_path = DATA_DIR / first_record["img_filename"]
    print("Image path:", image_path)
    print("Image exists:", image_path.is_file())
    image = load_image(image_path)
    example = convert_record_to_conversation(
        image,
        first_record
    )
    user_text = example["messages"][0]["content"][1]["text"]
    assistant_text = example["messages"][1]["content"][0]["text"]

    print("\nUSER PROMPT:")
    print(user_text)

    print("\nEXPECTED ASSISTANT ANSWER:")
    print(assistant_text)

    print("\nIMAGE:")
    print(example["messages"][0]["content"][0]["image"].size)

if __name__ == "__main__":
    main()